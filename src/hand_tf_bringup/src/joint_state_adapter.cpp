// Bridge the ankle-converted joint feedback to sensor_msgs/JointState.
//
// hand_ankle_transform's ankle_p2s_node republishes the driver's robot_interfaces/msg/JointStates with
// series-space ankles on /hand_tf/ankle_series_states. robot_state_publisher needs
// sensor_msgs/msg/JointState, so this adapter converts the type and maps the driver's semantic names
// to the loaded URDF's joint names: pass-through for Z01_edm_radar_head_v2 (the default), semantic ->
// vendor J_* when a T4 URDF is loaded (detected by J_arm_l_01). The URDF is still parsed to drop
// names it cannot move (fixed head/waist joints) instead of feeding them to TF.
// Known fixed joints are ignored quietly (reported in diagnostics); only names absent from the URDF
// are warned about, since those indicate a real driver/model mismatch.
//
// The ankle conversion itself lives in C++ upstream, not here: the real ankles are a parallel
// mechanism, the driver reports motor-space angles, and the URDF/MuJoCo model uses series space. The
// vendored robot_common::ankle_transform P2S path (Newton IK, pinv(J) velocity, J^T torque, right-leg
// mirroring) is reproduced in hand_ankle_transform. Feeding raw driver angles into TF exaggerates ankle
// roll and inverts the left ankle pitch.
//
// It also reports input starvation. A silent adapter is indistinguishable from a healthy one at the
// topic level, and the failure mode (robot_state_publisher latching a fixed-joint-only /hand_tf/tf_static)
// looks like a working TF tree, so the state is published explicitly as diagnostics.

#include <chrono>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/joint_states.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "urdf_model/model.h"
#include "urdf_parser/urdf_parser.h"

namespace
{
// Any non-zero exit makes the launch teardown fire and a Restart=on-failure supervisor re-arm the
// bringup once the driver is back.
constexpr int kStaleFeedbackExit = 74;

const std::unordered_map<std::string, std::string> kSemanticToUrdf = {
  {"head_yaw", "J_head_yaw"},
  {"head_pitch", "J_head_pitch"},
  {"left_shoulder_pitch", "J_arm_l_01"},
  {"left_shoulder_roll", "J_arm_l_02"},
  {"left_shoulder_yaw", "J_arm_l_03"},
  {"left_elbow", "J_arm_l_04"},
  {"left_wrist_yaw", "J_arm_l_05"},
  {"left_wrist_pitch", "J_arm_l_06"},
  {"left_wrist_roll", "J_arm_l_07"},
  {"right_shoulder_pitch", "J_arm_r_01"},
  {"right_shoulder_roll", "J_arm_r_02"},
  {"right_shoulder_yaw", "J_arm_r_03"},
  {"right_elbow", "J_arm_r_04"},
  {"right_wrist_yaw", "J_arm_r_05"},
  {"right_wrist_pitch", "J_arm_r_06"},
  {"right_wrist_roll", "J_arm_r_07"},
  {"waist_pitch", "J_waist_pitch"},
  {"waist_roll", "J_waist_roll"},
  {"waist_yaw", "J_waist_yaw"},
  {"left_hip_pitch", "J_hip_l_pitch"},
  {"left_hip_roll", "J_hip_l_roll"},
  {"left_hip_yaw", "J_hip_l_yaw"},
  {"left_knee", "J_knee_l_pitch"},
  {"left_ankle_pitch", "J_ankle_l_pitch"},
  {"left_ankle_roll", "J_ankle_l_roll"},
  {"right_hip_pitch", "J_hip_r_pitch"},
  {"right_hip_roll", "J_hip_r_roll"},
  {"right_hip_yaw", "J_hip_r_yaw"},
  {"right_knee", "J_knee_r_pitch"},
  {"right_ankle_pitch", "J_ankle_r_pitch"},
  {"right_ankle_roll", "J_ankle_r_roll"},
};

std::string urdfJointName(const std::string & name, bool map_names)
{
  if (!map_names) {
    return name;
  }
  const auto it = kSemanticToUrdf.find(name);
  return it == kSemanticToUrdf.end() ? name : it->second;
}

std::string join(const std::set<std::string> & names)
{
  std::string out;
  for (const auto & n : names) {
    if (!out.empty()) {
      out += ',';
    }
    out += n;
  }
  return out.empty() ? "-" : out;
}

std::string read_file(const std::string & path)
{
  std::ifstream fh(path);
  if (!fh) {
    throw std::runtime_error("cannot read " + path);
  }
  std::stringstream buf;
  buf << fh.rdbuf();
  return buf.str();
}
}  // namespace

class JointStateAdapter : public rclcpp::Node
{
public:
  JointStateAdapter()
  : Node("joint_state_adapter")
  {
    const auto urdf_path = declare_parameter<std::string>("urdf", "");
    input_topic_ = declare_parameter<std::string>("input_topic", "/hand_tf/ankle_series_states");
    const auto output_topic = declare_parameter<std::string>("output_topic", "joint_states");
    // The driver runs at 200 Hz, so one second of silence is already a hundred missing frames.
    threshold_ = declare_parameter<double>("starvation_threshold_sec", 1.0);
    // Teardown guard: once feedback has flowed and then stops, robot_state_publisher keeps latching
    // the fixed-joint chain on /hand_tf/tf_static with /hand_tf/tf gone silent, which answers torso-anchored lookups
    // confidently and wrongly. Exiting brings the whole bringup down instead. 0 disables; the
    // never-started case is covered by the wait_for_topic gate.
    exit_threshold_ = declare_parameter<double>("starvation_exit_sec", 120.0);
    // Deliberately not /diagnostics: that topic belongs to the live robot_monitor, and a test
    // workspace should not inject records into it. Point it there to integrate with robot_monitor.
    const auto diagnostics_topic =
      declare_parameter<std::string>("diagnostics_topic", "/hand_tf/diagnostics");

    if (urdf_path.empty()) {
      RCLCPP_FATAL(get_logger(), "urdf parameter is required");
      throw std::runtime_error("urdf not set");
    }
    const auto model = urdf::parseURDF(read_file(urdf_path));
    if (!model) {
      RCLCPP_FATAL(get_logger(), "cannot parse URDF: %s", urdf_path.c_str());
      throw std::runtime_error("URDF parse failed");
    }
    for (const auto & entry : model->joints_) {
      if (entry.second->type == urdf::Joint::FIXED) {
        fixed_joints_.insert(entry.first);
      } else {
        movable_joints_.insert(entry.first);
      }
    }
    uses_t4_joint_names_ = movable_joints_.count("J_arm_l_01") != 0;
    RCLCPP_INFO(
      get_logger(), "URDF %s (root %s): %zu movable joints",
      urdf_path.c_str(), model->getRoot()->name.c_str(), movable_joints_.size());

    pub_ = create_publisher<sensor_msgs::msg::JointState>(output_topic, 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(diagnostics_topic, 10);

    // The driver publishes best-effort at 200 Hz; matching reliability avoids a silently
    // incompatible subscription. Depth stays at 1 so we never replay a stale frame on startup.
    sub_ = create_subscription<robot_interfaces::msg::JointStates>(
      input_topic_, rclcpp::SensorDataQoS().keep_last(1),
      [this](robot_interfaces::msg::JointStates::SharedPtr msg) { on_states(*msg); });

    diag_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { publish_diagnostics(); });
  }

  bool tripped() const {return trip_exit_;}

private:
  void on_states(const robot_interfaces::msg::JointStates & in)
  {
    sensor_msgs::msg::JointState out;
    out.header.stamp = now();
    if (in.header.stamp.sec != 0 || in.header.stamp.nanosec != 0) {
      out.header.stamp = in.header.stamp;
    }

    for (const auto & js : in.states) {
      const std::string urdf_name = urdfJointName(js.joint_name, uses_t4_joint_names_);
      if (fixed_joints_.count(urdf_name) != 0) {
        if (ignored_fixed_names_.insert(js.joint_name).second) {
          RCLCPP_INFO(
            get_logger(), "joint \"%s\" (URDF \"%s\") is fixed in the loaded URDF; ignored in TF",
            js.joint_name.c_str(), urdf_name.c_str());
        }
        continue;
      }
      if (movable_joints_.count(urdf_name) == 0) {
        unmapped_names_.insert(js.joint_name);
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 10000,
          "joint \"%s\" (URDF \"%s\") is not defined in the loaded URDF; dropped from TF",
          js.joint_name.c_str(), urdf_name.c_str());
        continue;
      }
      out.name.push_back(urdf_name);
      out.position.push_back(js.position);
      out.velocity.push_back(js.velocity);
      out.effort.push_back(js.effort);
    }

    if (out.name.empty()) {
      return;
    }

    pub_->publish(out);
    last_rx_ = std::chrono::steady_clock::now();
    have_frame_ = true;
    ++frames_;

    if (starved_logged_) {
      RCLCPP_INFO(get_logger(), "joint feedback recovered");
      starved_logged_ = false;
    }
  }

  void publish_diagnostics()
  {
    const double gap = have_frame_ ?
      std::chrono::duration<double>(std::chrono::steady_clock::now() - last_rx_).count() : -1.0;
    const bool starved = !have_frame_ || gap > threshold_;

    if (starved) {
      const std::string detail = have_frame_ ?
        "last frame " + std::to_string(gap) + "s ago on " + input_topic_ :
        "no frames ever received on " + input_topic_;
      starved_logged_ = true;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "TF INPUT STARVED: %s. /hand_tf/tf is incomplete or stale; /hand_tf/tf_static alone is not evidence of a "
        "usable TF tree.", detail.c_str());
      if (exit_threshold_ > 0.0 && have_frame_ && gap > exit_threshold_ && !trip_exit_) {
        trip_exit_ = true;
        RCLCPP_ERROR(
          get_logger(),
          "feedback died after %zu frames (silent for %.1fs > %.1fs); exiting non-zero so the "
          "bringup comes down rather than keep serving a stale TF tree.",
          frames_, gap, exit_threshold_);
        rclcpp::shutdown();
        return;
      }
    }

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "joint_state_adapter input";
    status.hardware_id = "hand_tf_bringup";
    status.level = starved ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
      diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = starved ? "STARVED" : "receiving";
    status.values = {
      kv("input_topic", input_topic_),
      kv("frames_total", std::to_string(frames_)),
      kv("seconds_since_frame", have_frame_ ? std::to_string(gap) : "never"),
      kv("movable_joints", std::to_string(movable_joints_.size())),
      kv("fixed_joints_ignored", join(ignored_fixed_names_)),
      kv("unmapped_names_seen", join(unmapped_names_)),
    };

    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    arr.status = {status};
    diag_pub_->publish(arr);
  }

  static diagnostic_msgs::msg::KeyValue kv(const std::string & key, const std::string & value)
  {
    diagnostic_msgs::msg::KeyValue out;
    out.key = key;
    out.value = value;
    return out;
  }

  std::set<std::string> movable_joints_;
  std::set<std::string> fixed_joints_;
  std::set<std::string> ignored_fixed_names_;
  std::set<std::string> unmapped_names_;
  bool uses_t4_joint_names_{false};
  std::string input_topic_;
  double threshold_{1.0};
  double exit_threshold_{120.0};
  std::chrono::steady_clock::time_point last_rx_;
  bool have_frame_{false};
  bool trip_exit_{false};
  bool starved_logged_{false};
  std::size_t frames_{0};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<robot_interfaces::msg::JointStates>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<JointStateAdapter>();
  rclcpp::spin(node);
  const bool tripped = node->tripped();
  node.reset();
  rclcpp::shutdown();
  return tripped ? kStaleFeedbackExit : 0;
}

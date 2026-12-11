// Parallel->series ankle conversion for the TF bringup.
//
// The motion-control host bridges /robot/driver/joint_states, which carries motor-space (parallel)
// ankle angles. The URDF is series space, so feeding it raw tilts the feet by ~30 deg. robot_control
// normally does this conversion before publishing /robot/control/hardware_states, but that topic is
// not bridged to this machine, and under the default z01_pa_walk model it would be parallel anyway
// (ankle_in_series=false). This node applies the vendor P2S transform locally instead.
//
// Only the four ankle joints change; every other joint is copied through untouched.

#include <cmath>
#include <string>
#include <vector>

#include "hand_ankle_transform/ankle_transform.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/joint_states.hpp"

namespace at = robot_common::ankle_transform;

namespace
{

// FK(series) must reproduce the parallel target the IK was given. A large residual means the target
// was outside the ankle workspace and got clamped, i.e. the published angle is not the measured one.
double leg_residual(
  const char * const * leg_names, bool mirror,
  const std::vector<float> & series, const std::vector<float> & parallel,
  const std::vector<std::string> & names)
{
  Eigen::Vector<double, at::kLegJointNum> s, p;
  if (!at::extractLegJoints(leg_names, series, names, s) ||
    !at::extractLegJoints(leg_names, parallel, names, p))
  {
    return 0.0;
  }
  Eigen::Vector2d q = s.segment<2>(at::kAnklePitchIdx);
  Eigen::Vector2d target = p.segment<2>(at::kAnklePitchIdx);
  if (mirror) {
    q(1) = -q(1);
    target(0) = -target(0);
    target(1) = -target(1);
  }
  at::FastAnkleFk::CheckInput(q);
  at::FastAnkleIk::CheckInput(target);
  Eigen::Vector2d fk;
  at::FastAnkleFk::Calculate(q, fk);
  return (fk - target).norm();
}

}  // namespace

class AnkleP2SNode : public rclcpp::Node
{
public:
  AnkleP2SNode()
  : Node("ankle_p2s_node")
  {
    const auto input = declare_parameter<std::string>("input_topic", "/robot/driver/joint_states");
    const auto output =
      declare_parameter<std::string>("output_topic", "/hand_tf/ankle_series_states");

    // The driver publishes best-effort at 200 Hz; a reliable subscription would silently never match.
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    pub_ = create_publisher<robot_interfaces::msg::JointStates>(output, qos);
    sub_ = create_subscription<robot_interfaces::msg::JointStates>(
      input, qos,
      [this](robot_interfaces::msg::JointStates::SharedPtr msg) { on_states(*msg); });

    RCLCPP_INFO(get_logger(), "ankle P2S: %s -> %s", input.c_str(), output.c_str());
  }

private:
  void on_states(const robot_interfaces::msg::JointStates & in)
  {
    robot_interfaces::msg::JointStates out = in;

    std::vector<std::string> names;
    std::vector<float> pos, vel, eff;
    names.reserve(in.states.size());
    pos.reserve(in.states.size());
    vel.reserve(in.states.size());
    eff.reserve(in.states.size());
    for (const auto & s : in.states) {
      names.push_back(s.joint_name);
      pos.push_back(s.position);
      vel.push_back(s.velocity);
      eff.push_back(s.effort);
    }

    const std::vector<float> parallel_pos = pos;
    at::parallelToSeriesBothLegs(pos, vel, eff, names);

    for (std::size_t i = 0; i < out.states.size(); ++i) {
      out.states[i].position = pos[i];
      out.states[i].velocity = vel[i];
      out.states[i].effort = eff[i];
    }
    pub_->publish(out);

    int ankles = 0;
    for (const auto & n : names) {
      if (n == "left_ankle_pitch" || n == "left_ankle_roll" ||
        n == "right_ankle_pitch" || n == "right_ankle_roll")
      {
        ++ankles;
      }
    }
    if (ankles < 4) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "only %d/4 ankle joints present; feedback passed through untransformed", ankles);
      return;
    }

    const double worst = std::max(
      leg_residual(at::kLeftLegJointNames, false, pos, parallel_pos, names),
      leg_residual(at::kRightLegJointNames, true, pos, parallel_pos, names));
    if (worst > 1e-3) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "ankle target outside workspace (FK residual %.4f rad); series angle is clamped, "
        "not the measured one", worst);
    }
  }

  rclcpp::Publisher<robot_interfaces::msg::JointStates>::SharedPtr pub_;
  rclcpp::Subscription<robot_interfaces::msg::JointStates>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AnkleP2SNode>());
  rclcpp::shutdown();
  return 0;
}

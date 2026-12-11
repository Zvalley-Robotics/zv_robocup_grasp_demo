// IK services for the Z01 hand-centre frames.
//
//   ros2 run t4_ik_bench arm_ik_service
//   ros2 service call /ik/right_hand_pose t4_ik_bench/srv/ArmIk \
//     "{target: {header: {frame_id: torso_link}, pose: {...}}}"
//
// Each request carries the desired pose of HL (/ik/left_hand_pose) or HR
// (/ik/right_hand_pose) in the torso_link frame. A response is reachable=true only when the
// solver found a solution, MoveIt's own FK reproduces the target within tolerance, and the
// joint values respect the URDF bounds. Trajectory joint names retain the driver's semantic
// contract: the Z01 URDF already uses those names, and a T4 override is mapped back from J_*.
//
// The same solve is also exposed as topics: publishing a geometry_msgs/PoseStamped on
// /ik/{left,right}_hand_pose/target triggers one solve and publishes a
// t4_ik_bench/msg/ArmIkResult on /ik/{left,right}_hand_pose/result. Each service callback
// publishes its result on the same topic for that arm. The result header echoes the request
// header so subscribers can match results to requests. Service and topic calls share the
// per-arm plan cache and mutex.
//
// Frequent callers get the next joint command of a cached joint-space plan. When the target is
// unchanged and the measured joint state still lies on the plan, no IK is solved: the point
// after the nearest one is returned. A changed target or a measured state off the plan triggers
// a fresh IK solve from the current joints, and the resulting plan replaces the cached one.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/kinematics_base/kinematics_base.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/header.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <t4_ik_bench/msg/arm_ik_result.hpp>
#include <t4_ik_bench/srv/arm_ik.hpp>

namespace
{

// Z01 joint names are already the semantic contract; this table only applies when the urdf
// parameter is overridden to a T4 model.
const std::unordered_map<std::string, std::string> kUrdfToSemantic = {
  {"J_arm_l_01", "left_shoulder_pitch"},
  {"J_arm_l_02", "left_shoulder_roll"},
  {"J_arm_l_03", "left_shoulder_yaw"},
  {"J_arm_l_04", "left_elbow"},
  {"J_arm_l_05", "left_wrist_yaw"},
  {"J_arm_l_06", "left_wrist_pitch"},
  {"J_arm_l_07", "left_wrist_roll"},
  {"J_arm_r_01", "right_shoulder_pitch"},
  {"J_arm_r_02", "right_shoulder_roll"},
  {"J_arm_r_03", "right_shoulder_yaw"},
  {"J_arm_r_04", "right_elbow"},
  {"J_arm_r_05", "right_wrist_yaw"},
  {"J_arm_r_06", "right_wrist_pitch"},
  {"J_arm_r_07", "right_wrist_roll"},
};

std::string semanticJointName(const std::string& name)
{
  const auto it = kUrdfToSemantic.find(name);
  return it == kUrdfToSemantic.end() ? name : it->second;
}

std::string readFile(const std::string& path)
{
  std::ifstream in(path);
  if (!in)
  {
    throw std::runtime_error("cannot read " + path);
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

bool isZeroStamp(const builtin_interfaces::msg::Time& stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}

struct Arm
{
  std::string label;
  std::string group;
  std::string tip;
  const moveit::core::JointModelGroup* jmg = nullptr;
  std::vector<std::string> joint_names;
  std::vector<double> default_positions;
  bool ready = false;
  std::string error;

  // Cached joint-space plan for repeated calls with an unchanged target.
  std::mutex plan_mutex;
  bool plan_valid = false;
  Eigen::Isometry3d plan_target = Eigen::Isometry3d::Identity();
  std::vector<std::vector<double>> plan;

  // The class loader must outlive the instance it created, and the solver must die before the
  // node it was initialized with. Declaration order below is chosen for that destruction order.
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader{ "moveit_core",
                                                             "kinematics::KinematicsBase" };
  rclcpp::Node::SharedPtr node;
  pluginlib::UniquePtr<kinematics::KinematicsBase> solver;
};

}  // namespace

class ArmIkNode : public rclcpp::Node
{
public:
  ArmIkNode() : Node("arm_ik_service")
  {
    plugin_ = declare_parameter<std::string>("ik_plugin",
                                             "lma_kinematics_plugin/LMAKinematicsPlugin");
    timeout_sec_ = declare_parameter<double>("timeout_sec", 0.05);
    pos_tol_ = declare_parameter<double>("pos_tolerance", 5e-3);
    ori_tol_ = declare_parameter<double>("ori_tolerance", 5e-3);
    trajectory_step_ = std::max(1e-4, declare_parameter<double>("trajectory_step", 0.02));
    max_trajectory_points_ = static_cast<int>(
        std::max<int64_t>(1, declare_parameter<int64_t>("max_trajectory_points", 500)));
    deviation_tol_ = std::max(0.0, declare_parameter<double>("deviation_tolerance", 0.1));
    target_pos_tol_ = std::max(0.0, declare_parameter<double>("target_pos_tolerance", 1e-4));
    target_ori_tol_ = std::max(0.0, declare_parameter<double>("target_ori_tolerance", 1e-4));
    base_frame_ = declare_parameter<std::string>("base_frame", "torso_link");
    const std::string seed_topic = declare_parameter<std::string>("seed_topic", "/joint_states");

    std::string urdf_path = declare_parameter<std::string>("urdf", "");
    std::string srdf_path = declare_parameter<std::string>("srdf", "");
    if (urdf_path.empty())
    {
      urdf_path = ament_index_cpp::get_package_share_directory("hand_tf_bringup") +
                  "/description/Z01_edm_radar_head_v2/urdf/Z01_edm_radar_head.urdf";
    }
    if (srdf_path.empty())
    {
      srdf_path = ament_index_cpp::get_package_share_directory("t4_ik_bench") +
                  "/config/z01_edm_radar_head.srdf";
    }
    urdf_ = readFile(urdf_path);
    const std::string srdf = readFile(srdf_path);

    loadModel(urdf_path, srdf_path, srdf);

    left_ = std::make_unique<Arm>();
    right_ = std::make_unique<Arm>();
    setupArm(*left_, "left", "left_hand", "HL");
    setupArm(*right_, "right", "right_hand", "HR");

    left_result_pub_ = create_publisher<t4_ik_bench::msg::ArmIkResult>(
        "/ik/left_hand_pose/result", rclcpp::QoS(10));
    right_result_pub_ = create_publisher<t4_ik_bench::msg::ArmIkResult>(
        "/ik/right_hand_pose/result", rclcpp::QoS(10));

    left_service_ = create_service<t4_ik_bench::srv::ArmIk>(
        "/ik/left_hand_pose",
        [this](const std::shared_ptr<t4_ik_bench::srv::ArmIk::Request> request,
               std::shared_ptr<t4_ik_bench::srv::ArmIk::Response> response) {
          t4_ik_bench::msg::ArmIkResult result;
          solve(*left_, request->target, result);
          response->reachable = result.reachable;
          response->reused_plan = result.reused_plan;
          response->error_code = result.error_code;
          response->message = result.message;
          response->trajectory = result.trajectory;
          left_result_pub_->publish(result);
        });
    right_service_ = create_service<t4_ik_bench::srv::ArmIk>(
        "/ik/right_hand_pose",
        [this](const std::shared_ptr<t4_ik_bench::srv::ArmIk::Request> request,
               std::shared_ptr<t4_ik_bench::srv::ArmIk::Response> response) {
          t4_ik_bench::msg::ArmIkResult result;
          solve(*right_, request->target, result);
          response->reachable = result.reachable;
          response->reused_plan = result.reused_plan;
          response->error_code = result.error_code;
          response->message = result.message;
          response->trajectory = result.trajectory;
          right_result_pub_->publish(result);
        });

    left_target_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/ik/left_hand_pose/target", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          t4_ik_bench::msg::ArmIkResult result;
          solve(*left_, *msg, result);
          left_result_pub_->publish(result);
        });
    right_target_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/ik/right_hand_pose/target", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          t4_ik_bench::msg::ArmIkResult result;
          solve(*right_, *msg, result);
          right_result_pub_->publish(result);
        });

    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        seed_topic, rclcpp::QoS(10),
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) { onJointState(msg); });

    RCLCPP_INFO(get_logger(),
                "arm_ik_service ready: plugin=%s base=%s timeout=%.3fs, urdf=%s",
                plugin_.c_str(), base_frame_.c_str(), timeout_sec_, urdf_path.c_str());
    RCLCPP_INFO(get_logger(),
                "topic interface: /ik/{left,right}_hand_pose/target (PoseStamped) -> "
                "/ik/{left,right}_hand_pose/result (ArmIkResult)");
    RCLCPP_INFO(get_logger(),
                "plan cache: step=%.3f rad, max_points=%d, deviation=%.3f rad, "
                "same_target=%.1e m / %.1e rad, accept=%.1e m / %.1e rad",
                trajectory_step_, max_trajectory_points_, deviation_tol_, target_pos_tol_,
                target_ori_tol_, pos_tol_, ori_tol_);
    for (const Arm* arm : { left_.get(), right_.get() })
    {
      if (arm->ready)
      {
        RCLCPP_INFO(get_logger(),
                    "  %s_hand: group=%s tip=%s, %zu joints, seed from %s and URDF defaults",
                    arm->label.c_str(), arm->group.c_str(), arm->tip.c_str(),
                    arm->joint_names.size(), seed_topic.c_str());
      }
      else
      {
        RCLCPP_ERROR(get_logger(), "  %s_hand unavailable: %s", arm->label.c_str(),
                     arm->error.c_str());
      }
    }
  }

private:
  void loadModel(const std::string& urdf_path, const std::string& srdf_path,
                 const std::string& srdf)
  {
    (void)srdf_path;
    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);
    options.parameter_overrides(
        { rclcpp::Parameter("robot_description", urdf_) });
    loader_node_ = std::make_shared<rclcpp::Node>("arm_ik_service_model", options);

    robot_model_loader::RobotModelLoader::Options loader_options(urdf_, srdf);
    loader_options.load_kinematics_solvers_ = false;
    robot_model_loader::RobotModelLoader loader(loader_node_, loader_options);
    model_ = loader.getModel();
    if (!model_)
    {
      throw std::runtime_error("failed to load RobotModel from " + urdf_path);
    }
  }

  void setupArm(Arm& arm, const std::string& label, const std::string& group,
                const std::string& tip)
  {
    arm.label = label;
    arm.group = group;
    arm.tip = tip;

    arm.jmg = model_->getJointModelGroup(group);
    if (!arm.jmg)
    {
      arm.error = "SRDF has no group '" + group + "'";
      return;
    }

    try
    {
      rclcpp::NodeOptions options;
      options.allow_undeclared_parameters(true);
      options.automatically_declare_parameters_from_overrides(true);
      std::vector<rclcpp::Parameter> overrides{ rclcpp::Parameter("robot_description", urdf_) };
      if (plugin_.find("cached_ik") != std::string::npos)
      {
        const std::filesystem::path cache_dir =
            std::filesystem::temp_directory_path() / "t4_ik_bench_service_cache";
        std::filesystem::create_directories(cache_dir);
        overrides.emplace_back(rclcpp::Parameter("cached_ik_path", cache_dir.string()));
      }
      options.parameter_overrides(overrides);
      arm.node = std::make_shared<rclcpp::Node>("arm_ik_service_" + label, options);

      arm.solver = arm.loader.createUniqueInstance(plugin_);
      if (!arm.solver->initialize(arm.node, *model_, group, base_frame_, { tip }, 0.0))
      {
        arm.error = "initialize() returned false";
        return;
      }
    }
    catch (const std::exception& e)
    {
      arm.error = e.what();
      return;
    }

    arm.joint_names = arm.solver->getJointNames();
    if (arm.joint_names.empty())
    {
      arm.error = "empty joint name list";
      return;
    }

    moveit::core::RobotState defaults(model_);
    defaults.setToDefaultValues();
    arm.default_positions.reserve(arm.joint_names.size());
    for (const std::string& name : arm.joint_names)
    {
      const moveit::core::VariableBounds& bounds = model_->getVariableBounds(name);
      arm.default_positions.push_back(
          std::clamp(defaults.getVariablePosition(name), bounds.min_position_, bounds.max_position_));
    }

    arm.ready = true;
  }

  void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    const std::size_t count = std::min(msg->name.size(), msg->position.size());
    std::lock_guard<std::mutex> lock(seed_mutex_);
    for (std::size_t i = 0; i < count; ++i)
    {
      latest_positions_[msg->name[i]] = msg->position[i];
    }
  }

  std::vector<double> makeSeed(const Arm& arm)
  {
    std::map<std::string, double> latest;
    {
      std::lock_guard<std::mutex> lock(seed_mutex_);
      latest = latest_positions_;
    }

    std::vector<double> seed(arm.joint_names.size());
    for (std::size_t j = 0; j < arm.joint_names.size(); ++j)
    {
      const std::string& name = arm.joint_names[j];
      const auto it = latest.find(name);
      const double value = it != latest.end() ? it->second : arm.default_positions[j];
      const moveit::core::VariableBounds& bounds = model_->getVariableBounds(name);
      seed[j] = std::clamp(value, bounds.min_position_, bounds.max_position_);
    }
    return seed;
  }

  void reject(t4_ik_bench::msg::ArmIkResult& result, int32_t error_code,
              const std::string& message)
  {
    result.reachable = false;
    result.reused_plan = false;
    result.error_code = error_code;
    result.message = message;
  }

  bool sameTarget(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) const
  {
    const double pos_diff = (a.translation() - b.translation()).norm();
    const double ori_diff =
        std::abs(Eigen::AngleAxisd(a.rotation().transpose() * b.rotation()).angle());
    return pos_diff <= target_pos_tol_ && ori_diff <= target_ori_tol_;
  }

  // Nearest plan point by the largest per-joint difference, plus that distance.
  static std::pair<std::size_t, double> nearestOnPlan(const std::vector<std::vector<double>>& plan,
                                                      const std::vector<double>& q)
  {
    std::size_t best = 0;
    double best_dist = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < plan.size(); ++i)
    {
      double dist = 0.0;
      for (std::size_t j = 0; j < q.size(); ++j)
      {
        dist = std::max(dist, std::abs(plan[i][j] - q[j]));
      }
      if (dist < best_dist)
      {
        best_dist = dist;
        best = i;
      }
    }
    return { best, best_dist };
  }

  // Linear joint-space interpolation from start to goal, with at most one step per joint of
  // `step` radians. Endpoints are exact so the plan ends on the FK-verified solution.
  static std::vector<std::vector<double>> buildPlan(const std::vector<double>& start,
                                                    const std::vector<double>& goal, double step,
                                                    std::size_t max_points)
  {
    double max_delta = 0.0;
    for (std::size_t j = 0; j < start.size(); ++j)
    {
      max_delta = std::max(max_delta, std::abs(goal[j] - start[j]));
    }
    std::size_t segments = 1;
    if (max_delta > 0.0 && step > 0.0)
    {
      segments = static_cast<std::size_t>(std::ceil(max_delta / step));
    }
    segments = std::max<std::size_t>(1, std::min(segments, max_points));

    std::vector<std::vector<double>> plan(segments + 1, std::vector<double>(start.size()));
    plan.front() = start;
    plan.back() = goal;
    for (std::size_t i = 1; i < segments; ++i)
    {
      const double alpha = static_cast<double>(i) / static_cast<double>(segments);
      for (std::size_t j = 0; j < start.size(); ++j)
      {
        plan[i][j] = start[j] + alpha * (goal[j] - start[j]);
      }
    }
    return plan;
  }

  void fillNext(const Arm& arm, const std_msgs::msg::Header& target_header,
                const std::vector<double>& positions, bool reused_plan,
                t4_ik_bench::msg::ArmIkResult& result)
  {
    result.reachable = true;
    result.reused_plan = reused_plan;
    result.error_code = 0;
    result.trajectory.header = target_header;
    if (isZeroStamp(target_header.stamp))
    {
      result.trajectory.header.stamp = now();
    }
    result.trajectory.joint_names.clear();
    result.trajectory.joint_names.reserve(arm.joint_names.size());
    for (const std::string& name : arm.joint_names)
    {
      result.trajectory.joint_names.push_back(semanticJointName(name));
    }
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = positions;
    result.trajectory.points.push_back(point);
  }

  void solve(Arm& arm, const geometry_msgs::msg::PoseStamped& target_msg,
             t4_ik_bench::msg::ArmIkResult& result)
  {
    result.header = target_msg.header;
    std::string frame = target_msg.header.frame_id;
    if (!frame.empty() && frame.front() == '/')
    {
      frame.erase(0, 1);
    }
    if (frame != base_frame_)
    {
      reject(result, 2,
             "target frame must be '" + base_frame_ + "', got '" +
                 target_msg.header.frame_id + "'");
      RCLCPP_WARN(get_logger(), "%s: bad frame '%s'", arm.label.c_str(),
                  target_msg.header.frame_id.c_str());
      return;
    }

    geometry_msgs::msg::Pose target = target_msg.pose;
    const auto& p = target.position;
    const auto& o = target.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z) ||
        !std::isfinite(o.w))
    {
      reject(result, 2, "target pose contains non-finite values");
      return;
    }

    Eigen::Quaterniond q(o.w, o.x, o.y, o.z);
    if (!(q.norm() > 1e-9))
    {
      reject(result, 2, "target orientation is not a valid quaternion");
      return;
    }
    q.normalize();
    target.orientation.x = q.x();
    target.orientation.y = q.y();
    target.orientation.z = q.z();
    target.orientation.w = q.w();

    if (!arm.ready)
    {
      reject(result, 1, "solver unavailable: " + arm.error);
      return;
    }

    const std::vector<double> current = makeSeed(arm);

    Eigen::Isometry3d goal = Eigen::Isometry3d::Identity();
    goal.translation() << p.x, p.y, p.z;
    goal.linear() = q.toRotationMatrix();

    std::lock_guard<std::mutex> lock(arm.plan_mutex);

    if (arm.plan_valid && sameTarget(arm.plan_target, goal))
    {
      const auto nearest = nearestOnPlan(arm.plan, current);
      if (nearest.second <= deviation_tol_)
      {
        const std::size_t next = std::min(nearest.first + 1, arm.plan.size() - 1);
        fillNext(arm, target_msg.header, arm.plan[next], true, result);
        std::ostringstream message;
        message << "ok (cached plan, step " << next << "/" << (arm.plan.size() - 1) << ")";
        result.message = message.str();
        RCLCPP_DEBUG(get_logger(), "%s: %s", arm.label.c_str(), message.str().c_str());
        return;
      }
      RCLCPP_INFO(get_logger(),
                  "%s: measured joints are %.4f rad off the cached plan, solving again",
                  arm.label.c_str(), nearest.second);
    }

    std::vector<double> solution;
    moveit_msgs::msg::MoveItErrorCodes code;
    const auto solve_start = std::chrono::steady_clock::now();
    const bool ok = arm.solver->searchPositionIK(target, current, timeout_sec_, solution, code);
    const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - solve_start)
            .count();

    if (!ok || code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
        solution.size() != arm.joint_names.size())
    {
      arm.plan_valid = false;
      arm.plan.clear();
      std::ostringstream message;
      message << "no IK solution (moveit_error_code=" << code.val << ", " << std::fixed
              << std::setprecision(1) << ms << " ms)";
      reject(result, 1, message.str());
      RCLCPP_INFO(get_logger(), "%s: %s", arm.label.c_str(), message.str().c_str());
      return;
    }

    moveit::core::RobotState check(model_);
    check.setToDefaultValues();
    std::map<std::string, double> values;
    for (std::size_t j = 0; j < arm.joint_names.size(); ++j)
    {
      values[arm.joint_names[j]] = solution[j];
    }
    check.setVariablePositions(values);
    check.update();

    const Eigen::Isometry3d achieved =
        check.getGlobalLinkTransform(base_frame_).inverse() *
        check.getGlobalLinkTransform(arm.tip);
    const double pos_err = (achieved.translation() - goal.translation()).norm();
    const double ori_err =
        std::abs(Eigen::AngleAxisd(goal.rotation().transpose() * achieved.rotation()).angle());
    const bool bounds_ok = check.satisfiesBounds(arm.jmg);

    if (!bounds_ok || pos_err > pos_tol_ || ori_err > ori_tol_)
    {
      arm.plan_valid = false;
      arm.plan.clear();
      std::ostringstream message;
      message << "IK solution rejected by FK check (pos_err=" << std::fixed
              << std::setprecision(6) << pos_err << " m, ori_err=" << std::setprecision(6)
              << ori_err << " rad, within_bounds=" << (bounds_ok ? "true" : "false") << ")";
      reject(result, 1, message.str());
      RCLCPP_WARN(get_logger(), "%s: %s", arm.label.c_str(), message.str().c_str());
      return;
    }

    arm.plan = buildPlan(current, solution, trajectory_step_,
                         static_cast<std::size_t>(max_trajectory_points_));
    arm.plan_target = goal;
    arm.plan_valid = true;

    const std::size_t next = arm.plan.size() > 1 ? 1 : 0;
    fillNext(arm, target_msg.header, arm.plan[next], false, result);
    std::ostringstream message;
    message << "ok (new plan, step " << next << "/" << (arm.plan.size() - 1) << ", "
            << std::fixed << std::setprecision(1) << ms << " ms)";
    result.message = message.str();
    RCLCPP_INFO(get_logger(), "%s: %s", arm.label.c_str(), message.str().c_str());
  }

  std::string plugin_;
  double timeout_sec_ = 0.05;
  double pos_tol_ = 5e-3;
  double ori_tol_ = 5e-3;
  double trajectory_step_ = 0.02;
  int max_trajectory_points_ = 500;
  double deviation_tol_ = 0.1;
  double target_pos_tol_ = 1e-4;
  double target_ori_tol_ = 1e-4;
  std::string base_frame_ = "torso_link";
  std::string urdf_;

  rclcpp::Node::SharedPtr loader_node_;
  moveit::core::RobotModelPtr model_;
  std::unique_ptr<Arm> left_;
  std::unique_ptr<Arm> right_;

  rclcpp::Service<t4_ik_bench::srv::ArmIk>::SharedPtr left_service_;
  rclcpp::Service<t4_ik_bench::srv::ArmIk>::SharedPtr right_service_;
  rclcpp::Publisher<t4_ik_bench::msg::ArmIkResult>::SharedPtr left_result_pub_;
  rclcpp::Publisher<t4_ik_bench::msg::ArmIkResult>::SharedPtr right_result_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr left_target_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr right_target_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

  std::mutex seed_mutex_;
  std::map<std::string, double> latest_positions_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try
  {
    auto node = std::make_shared<ArmIkNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  }
  catch (const std::exception& e)
  {
    std::cerr << "arm_ik_service failed: " << e.what() << "\n";
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}

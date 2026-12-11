// Block until the driver joint feedback has a publisher, then exit 0.
//
// Purpose: robot_state_publisher latches its fixed-joint transforms onto /hand_tf/tf_static the moment it
// starts. If it starts before the driver is up, /hand_tf/tf stays empty while /hand_tf/tf_static already carries the
// fixed waist chain, so anything anchoring on the torso origin resolves successfully against a
// half-built tree, and tools that test "is TF up" see a false positive. Gating the launch of
// robot_state_publisher behind this check removes that window entirely.

#include <chrono>
#include <string>

#include "rclcpp/rclcpp.hpp"

class WaitForTopic : public rclcpp::Node
{
public:
  WaitForTopic()
  : Node("wait_for_topic")
  {
    topic_ = declare_parameter<std::string>("topic", "/robot/driver/joint_states");
    timeout_ = declare_parameter<double>("timeout_sec", 0.0);
    // As a launch gate, timing out means "start anyway, the tree will be visibly broken". As a
    // service precondition it means "do not start at all": the caller retries, which is what
    // recovers a DDS participant that came up before the network and bound to loopback.
    require_publisher_ = declare_parameter<bool>("require_publisher", false);
    started_ = std::chrono::steady_clock::now();
    // count_publishers reflects discovered remote endpoints, so no subscription handshake on a topic
    // whose QoS we might otherwise mismatch.
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { poll(); });
  }

  bool found() const {return found_;}

private:
  void poll()
  {
    const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();

    if (count_publishers(topic_) > 0) {
      found_ = true;
      RCLCPP_INFO(
        get_logger(), "publisher present on %s after %.1fs - releasing robot_state_publisher",
        topic_.c_str(), elapsed);
      rclcpp::shutdown();
      return;
    }

    if (timeout_ > 0.0 && elapsed >= timeout_) {
      if (require_publisher_) {
        RCLCPP_ERROR(
          get_logger(),
          "timed out after %.1fs and no publisher appeared on %s. Refusing to start: nothing would "
          "be published. If the robot stack is up and this still happens, this process most likely "
          "joined DDS on loopback only (boot-time interface race) - a retry re-creates the "
          "participant.", elapsed, topic_.c_str());
      } else {
        RCLCPP_ERROR(
          get_logger(),
          "timed out after %.1fs waiting for a publisher on %s. Starting TF anyway: /hand_tf/tf will stay "
          "empty and /hand_tf/tf_static will hold only the fixed joints. Watch the adapter STARVED "
          "diagnostics.", elapsed, topic_.c_str());
      }
      rclcpp::shutdown();
      return;
    }

    if (elapsed - last_note_ >= 5.0) {
      last_note_ = elapsed;
      if (timeout_ <= 0.0) {
        RCLCPP_INFO(
          get_logger(), "waiting for a publisher on %s (%.0fs elapsed, wait forever)",
          topic_.c_str(), elapsed);
      } else {
        RCLCPP_INFO(
          get_logger(), "waiting for a publisher on %s (%.0fs elapsed, wait limit %.0fs)",
          topic_.c_str(), elapsed, timeout_);
      }
    }
  }

  std::string topic_;
  double timeout_{0.0};
  double last_note_{0.0};
  bool require_publisher_{false};
  bool found_{false};
  std::chrono::steady_clock::time_point started_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WaitForTopic>();
  rclcpp::spin(node);
  const bool found = node->found();
  node.reset();
  rclcpp::shutdown();
  return found ? 0 : 1;
}
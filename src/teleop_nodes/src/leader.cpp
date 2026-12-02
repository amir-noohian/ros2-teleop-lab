#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "teleop_interfaces/msg/leader_state.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("leader");

  auto position_pub = node->create_publisher<teleop_interfaces::msg::LeaderState>(
  "leader/position", rclcpp::QoS(10).best_effort().durability_volatile());

  auto force_sub = node->create_subscription<std_msgs::msg::Float64>(
    "follower/force",
    rclcpp::QoS(10),
    [logger = node->get_logger()](std_msgs::msg::Float64::ConstSharedPtr sample) {
      RCLCPP_INFO(logger, "Received force: %.2f N", sample->data);
    });

  double position = 0.0;

    auto reset_service = node->create_service<std_srvs::srv::Trigger>(
    "leader/reset",
    [&position](
        std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        position = 0.0;
        response->success = true;
        response->message = "Leader position reset";
    });


  auto timer = node->create_wall_timer(
    std::chrono::milliseconds(100),
    [position_pub, &position]() {
      teleop_interfaces::msg::LeaderState sample;
      sample.position = position;
      sample.velocity = 1.0;  // rad/s in this synthetic trajectory
      position_pub->publish(sample);
      position += 0.1;
    });

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

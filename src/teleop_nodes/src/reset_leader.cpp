#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

int main(int argc, char * argv[])
{
  using Trigger = std_srvs::srv::Trigger;

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("reset_leader");
  auto client = node->create_client<Trigger>("leader/reset");

  if (!client->wait_for_service(std::chrono::seconds(3))) {
    RCLCPP_ERROR(node->get_logger(), "Reset service unavailable");
    rclcpp::shutdown();
    return 1;
  }

  auto request = std::make_shared<Trigger::Request>();
  auto future = client->async_send_request(request);

  if (rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(3)) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "No reset response received");
    rclcpp::shutdown();
    return 1;
  }

  const auto response = future.get();
  RCLCPP_INFO(node->get_logger(), "%s", response->message.c_str());

  rclcpp::shutdown();
  return response->success ? 0 : 1;
}
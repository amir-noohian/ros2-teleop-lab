#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "teleop_interfaces/action/collect_samples.hpp"

int main(int argc, char * argv[])
{
  using Action = teleop_interfaces::action::CollectSamples;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;
  using Seconds = std::chrono::seconds;
  using FutureCode = rclcpp::FutureReturnCode;
  using ResultCode = rclcpp_action::ResultCode;

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("collect_samples_client");
  const auto logger = node->get_logger();
  const bool cancel_early = node->declare_parameter<bool>("cancel_early", false);

  auto client = rclcpp_action::create_client<Action>(
    node, "follower/collect_samples");

  auto fail = [&logger](const char * message) {
    RCLCPP_ERROR(logger, "%s", message);
    rclcpp::shutdown();
    return 1;
  };

  if (!client->wait_for_action_server(Seconds(3))) {
    return fail("Action server unavailable");
  }

  Action::Goal goal;
  goal.sample_count = cancel_early ? 20 : 5;

  rclcpp_action::Client<Action>::SendGoalOptions options;
  options.feedback_callback =
    [logger](GoalHandle::SharedPtr, std::shared_ptr<const Action::Feedback> feedback) {
      RCLCPP_INFO(logger, "Collected %u samples",
        static_cast<unsigned>(feedback->samples_collected));
    };

  auto goal_future = client->async_send_goal(goal, options);
  if (rclcpp::spin_until_future_complete(node, goal_future, Seconds(3)) !=
    FutureCode::SUCCESS)
  {
    return fail("No goal response received");
  }

  auto goal_handle = goal_future.get();
  if (!goal_handle) {
    return fail("Goal rejected");
  }

  auto result_future = client->async_get_result(goal_handle);

  if (cancel_early &&
    rclcpp::spin_until_future_complete(node, result_future, Seconds(2)) ==
    FutureCode::TIMEOUT)
  {
    RCLCPP_INFO(logger, "Requesting cancellation");
    auto cancel_future = client->async_cancel_goal(goal_handle);
    if (rclcpp::spin_until_future_complete(node, cancel_future, Seconds(3)) !=
      FutureCode::SUCCESS)
    {
      return fail("No cancellation response received");
    }
  }

  if (rclcpp::spin_until_future_complete(node, result_future, Seconds(10)) !=
    FutureCode::SUCCESS)
  {
    return fail("No final result received");
  }

  const auto result = result_future.get();
  if (result.code != ResultCode::SUCCEEDED && result.code != ResultCode::CANCELED) {
    return fail("Goal ended without success or cancellation");
  }

  RCLCPP_INFO(logger, "%s | samples: %u | last position: %.2f rad",
    result.code == ResultCode::CANCELED ? "Canceled" : "Succeeded",
    static_cast<unsigned>(result.result->samples_collected),
    result.result->last_position);

  const auto expected = cancel_early ? ResultCode::CANCELED : ResultCode::SUCCEEDED;
  rclcpp::shutdown();
  return result.code == expected ? 0 : 1;
}
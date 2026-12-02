#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>
// #include <mutex>
#include <atomic>
// #include <cmath>
// #include <limits>
// #include <deque>

#include <cmath>
#include <vector>

#include "rcl_interfaces/msg/set_parameters_result.hpp"

#include "realtime_tools/realtime_buffer.h"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/float64.hpp"
#include "teleop_interfaces/action/collect_samples.hpp"
#include "teleop_interfaces/msg/leader_state.hpp"

#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"


class FollowerHardware
{
public:
  virtual ~FollowerHardware() = default;
  virtual double read_position() const = 0;
  virtual void write_force(double force) = 0;
};

class SimulatedFollowerHardware final : public FollowerHardware
{
public:
  double read_position() const override
  {
    return 0.0;
  }

  void write_force(double force) override
  {
    commanded_force_ = force;
  }

private:
  double commanded_force_ = 0.0;
};

int main(int argc, char * argv[])
{
  using CollectSamples = teleop_interfaces::action::CollectSamples;
  using GoalHandlePtr = std::shared_ptr<rclcpp_action::ServerGoalHandle<CollectSamples>>;
  using LeaderState = teleop_interfaces::msg::LeaderState;

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("follower");

  auto gain_validator = node->add_on_set_parameters_callback(
  [](const std::vector<rclcpp::Parameter> & updates) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto & parameter : updates) {
      if (parameter.get_name() != "spring_gain") {
        continue;
      }

      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        result.successful = false;
        result.reason = "spring_gain must be a double";
        return result;
      }

      const double gain = parameter.as_double();
      if (!std::isfinite(gain) || gain < 0.0) {
        result.successful = false;
        result.reason = "spring_gain must be finite and nonnegative";
        return result;
      }
    }

    return result;
  });

    node->declare_parameter<double>("spring_gain", 2.0);

    using Force = std_msgs::msg::Float64;
    using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

    rclcpp_lifecycle::LifecyclePublisher<Force>::SharedPtr force_pub;

    node->register_on_configure([&](const rclcpp_lifecycle::State &) {
    force_pub = node->create_publisher<Force>("follower/force", rclcpp::QoS(10));
    return CallbackReturn::SUCCESS;
    });

    node->register_on_activate([&force_pub](const rclcpp_lifecycle::State &) {
    force_pub->on_activate();
    return CallbackReturn::SUCCESS;
    });

    node->register_on_deactivate([&force_pub](const rclcpp_lifecycle::State &) {
    force_pub->on_deactivate();
    return CallbackReturn::SUCCESS;
    });

    node->register_on_cleanup([&force_pub](const rclcpp_lifecycle::State &) {
    force_pub.reset();
    return CallbackReturn::SUCCESS;
    });

    node->register_on_shutdown([&force_pub](const rclcpp_lifecycle::State &) {
    force_pub.reset();
    return CallbackReturn::SUCCESS;
    });

  GoalHandlePtr active_goal;
  std::uint32_t count = 0;
  double last_position = 0.0;

  auto make_result = [&count, &last_position]() {
    auto result = std::make_shared<CollectSamples::Result>();
    result->samples_collected = count;
    result->last_position = last_position;
    return result;
  };

  auto action_server = rclcpp_action::create_server<CollectSamples>(
    node, "follower/collect_samples",
    [&active_goal](
      const rclcpp_action::GoalUUID &,
      std::shared_ptr<const CollectSamples::Goal> goal)
    {
      if (active_goal || goal->sample_count == 0) {
        return rclcpp_action::GoalResponse::REJECT;
      }
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](GoalHandlePtr) {
    return rclcpp_action::CancelResponse::ACCEPT;
    },
    [&active_goal, &count, &last_position](GoalHandlePtr goal_handle) {
    count = 0;
    last_position = 0.0;
    active_goal = goal_handle;
    });

    struct MotionSample
    {
    double position;
    double velocity;
    bool valid;
    std::chrono::steady_clock::time_point received_at{};
    double spring_gain{2.0};
    };

    realtime_tools::RealtimeBuffer<MotionSample> motion_buffer(
    MotionSample{0.0, 0.0, false});

    auto position_sub = node->create_subscription<LeaderState>(
    "leader/position", rclcpp::QoS(1).best_effort().durability_volatile(),
    [&active_goal, &count, &last_position, make_result,
    &motion_buffer, &node](
    LeaderState::ConstSharedPtr sample)
    {

    const double spring_gain = node->get_parameter("spring_gain").as_double();

    motion_buffer.writeFromNonRT(MotionSample{
      sample->position,
      sample->velocity,
      true,
      std::chrono::steady_clock::now(),
      spring_gain
    });


    RCLCPP_INFO(rclcpp::get_logger("follower"), "Processing position %.2f rad",
        sample->position);

      if (!active_goal || active_goal->is_canceling()) {
        return;
      }

      ++count;
      last_position = sample->position;

      auto feedback = std::make_shared<CollectSamples::Feedback>();
      feedback->samples_collected = count;
      active_goal->publish_feedback(feedback);

      if (count == active_goal->get_goal()->sample_count) {
        active_goal->succeed(make_result());
        active_goal.reset();
      }
    });

  auto cancel_timer = node->create_wall_timer(
    std::chrono::milliseconds(100),
    [&active_goal, make_result]() {
      if (active_goal && active_goal->is_canceling()) {
        active_goal->canceled(make_result());
        active_goal.reset();
      }
    });


  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions{}, 2);
  executor.add_node(node->get_node_base_interface());

  std::atomic<double> latest_force{0.0};

  std::uint64_t control_ticks = 0;
  std::uint64_t deadline_misses = 0;
  double worst_start_lateness_us = 0.0;

  SimulatedFollowerHardware simulated_hardware;
  FollowerHardware & hardware = simulated_hardware;

  std::thread worker(
    [logger = node->get_logger(), &hardware, &motion_buffer, &latest_force, &control_ticks, &deadline_misses, &worst_start_lateness_us]() {
      using Clock = std::chrono::steady_clock;
      const auto period = std::chrono::milliseconds(10);
      const auto stale_after = std::chrono::milliseconds(300);
      auto next_tick = Clock::now();


      while (rclcpp::ok()) {


      const auto started_at = Clock::now();
      const double lateness_us =
        std::chrono::duration<double, std::micro>(started_at - next_tick).count();

      ++control_ticks;
      if (lateness_us > worst_start_lateness_us) {
        worst_start_lateness_us = lateness_us;
}

        const MotionSample sample = *motion_buffer.readFromRT();
        const auto now = Clock::now();
        const bool fresh =
          sample.valid && now - sample.received_at <= stale_after;

        const double local_position = hardware.read_position();
        const double candidate_force =
          fresh ? -sample.spring_gain * (sample.position - local_position) : 0.0;

        hardware.write_force(candidate_force);
        latest_force.store(candidate_force);

        const auto finished_at = Clock::now();
        next_tick += period;

        if (finished_at >= next_tick) {
          ++deadline_misses;
          next_tick = finished_at + period;
        }

        std::this_thread::sleep_until(next_tick);
      }
    });


    auto force_timer = node->create_wall_timer(
    std::chrono::milliseconds(100),
    [&force_pub, &latest_force]() {
      if (!force_pub || !force_pub->is_activated()) {
        return;
      }

      Force message;
      message.data = latest_force.load();
      force_pub->publish(message);
    });


  executor.spin();
  rclcpp::shutdown();
  worker.join();

  RCLCPP_INFO(node->get_logger(),
  "Control ticks: %llu | Deadline misses: %llu | Worst start lateness: %.1f us",
  static_cast<unsigned long long>(control_ticks),
  static_cast<unsigned long long>(deadline_misses),
  worst_start_lateness_us);


  return 0;
}

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <algorithm>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "teleop_interfaces/msg/leader_state.hpp"

std::int64_t steady_now_ns()
{
  using namespace std::chrono;
  return duration_cast<nanoseconds>(
    steady_clock::now().time_since_epoch()).count();
}

int main(int argc, char * argv[])
{
  using Sample = teleop_interfaces::msg::LeaderState;

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ros_rtt");
  const auto role = node->declare_parameter<std::string>("role", "probe");
  const auto qos = rclcpp::QoS(1).reliable().durability_volatile();

  if (role == "echo") {
    auto reply_pub = node->create_publisher<Sample>("rtt/reply", qos);
    auto request_sub = node->create_subscription<Sample>(
      "rtt/request", qos,
      [reply_pub](Sample::ConstSharedPtr sample) {
        reply_pub->publish(*sample);
      });

    rclcpp::spin(node);
  } else if (role == "probe") {
    constexpr std::uint64_t warmup_requests = 20;
    constexpr std::uint64_t measured_requests = 200;
    constexpr std::uint64_t total_requests = warmup_requests + measured_requests;
    constexpr std::int64_t reply_deadline_ns = 90000000;  // 90 ms

    std::uint64_t next_sequence = 1;
    std::uint64_t last_accepted = 0;
    bool completed = false;

    std::vector<double> rtt_us;
    rtt_us.reserve(measured_requests);

    rclcpp::executors::SingleThreadedExecutor executor;

    auto request_pub = node->create_publisher<Sample>("rtt/request", qos);
    auto reply_sub = node->create_subscription<Sample>(
    "rtt/reply", qos,
    [&next_sequence, &last_accepted, &rtt_us](Sample::ConstSharedPtr sample) {
        const auto elapsed_ns = steady_now_ns() - sample->sent_steady_ns;

        if (sample->sequence <= warmup_requests ||
        sample->sequence != next_sequence - 1 ||
        sample->sequence == last_accepted ||
        elapsed_ns < 0 || elapsed_ns > reply_deadline_ns)
        {
        return;
        }

        last_accepted = sample->sequence;
        rtt_us.push_back(static_cast<double>(elapsed_ns) / 1000.0);
    });

    auto timer = node->create_wall_timer(
    std::chrono::milliseconds(100),
    [request_pub, &next_sequence, &completed, &executor]() {
        if (next_sequence > total_requests) {
        completed = true;
        executor.cancel();
        return;
        }

        Sample sample;
        sample.sequence = next_sequence++;
        sample.position = 0.1 * static_cast<double>(sample.sequence - 1);
        sample.velocity = 1.0;
        sample.sent_steady_ns = steady_now_ns();
        request_pub->publish(sample);
    });

    executor.add_node(node);
    executor.spin();

    if (completed) {
    RCLCPP_INFO(node->get_logger(), "On-time replies: %zu | Missed deadline: %zu",
        rtt_us.size(), static_cast<std::size_t>(measured_requests) - rtt_us.size());

    if (!rtt_us.empty()) {
        std::sort(rtt_us.begin(), rtt_us.end());
        const auto n = rtt_us.size();
        const double median = (rtt_us[(n - 1) / 2] + rtt_us[n / 2]) / 2.0;
        const auto p99_index = (99 * n + 99) / 100 - 1;

        RCLCPP_INFO(node->get_logger(), "On-time RTT median: %.1f us | p99: %.1f us",
        median, rtt_us[p99_index]);
    }
    }
  } else {
    RCLCPP_ERROR(node->get_logger(), "role must be probe or echo");
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
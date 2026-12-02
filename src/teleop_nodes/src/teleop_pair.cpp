#include <chrono>
#include <memory>
#include <cstdint>
#include <algorithm>
#include <vector>
#include <cmath>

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
  using LeaderState = teleop_interfaces::msg::LeaderState;

  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);

  auto leader = std::make_shared<rclcpp::Node>("leader", options);
  auto follower = std::make_shared<rclcpp::Node>("follower", options);
  const auto qos = rclcpp::QoS(1).best_effort();

  auto publisher = leader->create_publisher<LeaderState>("leader/position", qos);

    constexpr std::size_t warmup_samples = 20;
    constexpr std::size_t measured_samples = 200;
    std::size_t received = 0;
    std::vector<double> latency_us;
    latency_us.reserve(measured_samples);

    std::uint64_t last_sequence = 0;
    std::uint64_t skipped = 0;

    std::int64_t last_arrival_ns = 0;
    std::vector<double> jitter_us;
    jitter_us.reserve(measured_samples - 1);

    std::int64_t last_sent_ns = 0;
    std::vector<double> send_jitter_us;
    send_jitter_us.reserve(measured_samples - 1);

    std::vector<double> delivery_variation_us;
delivery_variation_us.reserve(measured_samples - 1);

  auto subscription = follower->create_subscription<LeaderState>(
    "leader/position", qos,
    [&received, &latency_us, &last_sequence, &skipped, &last_arrival_ns, &jitter_us, &last_sent_ns, &send_jitter_us, &delivery_variation_us, logger = follower->get_logger()](
    LeaderState::ConstSharedPtr sample)
    {
    const auto now_ns = steady_now_ns();
    if (++received <= warmup_samples || latency_us.size() == measured_samples) {
        return;
    }

    if (last_sequence != 0 && sample->sequence > last_sequence) {
        skipped += sample->sequence - last_sequence - 1;
        }

    if (last_sequence != 0 && sample->sequence == last_sequence + 1) {
    constexpr double expected_interval_us = 100000.0;

    const double arrival_interval_us =
        static_cast<double>(now_ns - last_arrival_ns) / 1000.0;
    const double send_interval_us =
        static_cast<double>(sample->sent_steady_ns - last_sent_ns) / 1000.0;

    delivery_variation_us.push_back(
        std::abs(arrival_interval_us - send_interval_us));

    jitter_us.push_back(std::abs(arrival_interval_us - expected_interval_us));
    send_jitter_us.push_back(std::abs(send_interval_us - expected_interval_us));
    }

    last_arrival_ns = now_ns;
    last_sent_ns = sample->sent_steady_ns;

    last_sequence = sample->sequence;

    latency_us.push_back(static_cast<double>(now_ns - sample->sent_steady_ns) / 1000.0);

    if (latency_us.size() == measured_samples) {
        RCLCPP_INFO(logger, "Collected 200 samples. Press Ctrl+C for the summary.");
    }
    }
    );

    RCLCPP_INFO(
    leader->get_logger(),
    "Intra-process subscribers: %zu",
    publisher->get_intra_process_subscription_count());

  double position = 0.0;
  std::uint64_t next_sequence = 1;
  auto timer = leader->create_wall_timer(
    std::chrono::milliseconds(100),
    [publisher, &position, &next_sequence]() {
      LeaderState sample;
      sample.position = position;
      sample.velocity = 1.0;
      sample.sequence = next_sequence++;
      sample.sent_steady_ns = steady_now_ns();
      publisher->publish(sample);
      position += 0.1;
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(leader);
  executor.add_node(follower);
  executor.spin();

    if (!jitter_us.empty()) {
    std::sort(jitter_us.begin(), jitter_us.end());
    const auto p99_index = (99 * jitter_us.size() + 99) / 100 - 1;

    RCLCPP_INFO(follower->get_logger(),
        "Arrival jitter p99: %.1f us | intervals: %zu",
        jitter_us[p99_index], jitter_us.size());

    std::sort(send_jitter_us.begin(), send_jitter_us.end());
    RCLCPP_INFO(follower->get_logger(), "Send jitter p99: %.1f us",
        send_jitter_us[p99_index]);

    std::sort(delivery_variation_us.begin(), delivery_variation_us.end());
    RCLCPP_INFO(follower->get_logger(), "Delivery variation p99: %.1f us",
    delivery_variation_us[p99_index]);
    }

  RCLCPP_INFO(follower->get_logger(), "Skipped samples: %llu",
  static_cast<unsigned long long>(skipped));

  if (latency_us.size() == measured_samples) {
    std::sort(latency_us.begin(), latency_us.end());

    const double median = (latency_us[99] + latency_us[100]) / 2.0;
    const double p99 = latency_us[197];

    RCLCPP_INFO(follower->get_logger(), "Median: %.1f us | p99: %.1f us",
        median, p99);
    }

  rclcpp::shutdown();
  return 0;
}

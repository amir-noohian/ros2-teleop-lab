#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

#include <endian.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

int main()
{
  using Clock = std::chrono::steady_clock;
  constexpr std::size_t warmup_samples = 20;
  constexpr std::size_t measured_samples = 200;
  constexpr auto period = std::chrono::milliseconds(100);
  static_assert(sizeof(double) == sizeof(std::uint64_t), "Expected 8-byte doubles");

  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    std::perror("socket");
    return 1;
  }

  sockaddr_in echo{};
  echo.sin_family = AF_INET;
  echo.sin_port = htons(42420);
  echo.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

  const timeval timeout{0, 90000};
  if (connect(fd, reinterpret_cast<const sockaddr *>(&echo), sizeof(echo)) < 0 ||
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0)
  {
    std::perror("UDP setup");
    close(fd);
    return 1;
  }

  auto double_to_wire = [](double value) {
    std::uint64_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return htobe64(bits);
  };

  std::vector<double> rtt_us;
  rtt_us.reserve(measured_samples);
  std::size_t valid_replies = 0;
  std::size_t missed_replies = 0;
  auto next_tick = Clock::now();

  for (std::uint64_t sequence = 1;
    rtt_us.size() < measured_samples && sequence <= 300; ++sequence)
  {
    std::this_thread::sleep_until(next_tick);
    next_tick += period;

    std::array<std::uint64_t, 4> packet{
      htobe64(sequence),
      0,
      double_to_wire(0.1 * static_cast<double>(sequence - 1)),
      double_to_wire(1.0)
    };

    const auto sent = Clock::now();
    const auto sent_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      sent.time_since_epoch()).count();
    packet[1] = htobe64(static_cast<std::uint64_t>(sent_ns));

    if (send(fd, packet.data(), sizeof(packet), 0) !=
      static_cast<ssize_t>(sizeof(packet)))
    {
      ++missed_replies;
      continue;
    }

    std::array<unsigned char, sizeof(packet) + 1> reply{};
    const auto bytes = recv(fd, reply.data(), reply.size(), 0);
    const auto arrived = Clock::now();

    if (bytes != static_cast<ssize_t>(sizeof(packet)) ||
      std::memcmp(packet.data(), reply.data(), sizeof(packet)) != 0)
    {
      ++missed_replies;
      continue;
    }

    if (++valid_replies > warmup_samples) {
      rtt_us.push_back(
        std::chrono::duration<double, std::micro>(arrived - sent).count());
    }
  }

  close(fd);

  std::printf("Missed replies: %zu\n", missed_replies);
  if (rtt_us.size() != measured_samples) {
    std::fprintf(stderr, "Collected only %zu samples. Check the echo process.\n",
      rtt_us.size());
    return 1;
  }

  std::sort(rtt_us.begin(), rtt_us.end());
  const double median = (rtt_us[99] + rtt_us[100]) / 2.0;
  std::printf("UDP RTT median: %.1f us | p99: %.1f us\n", median, rtt_us[197]);
  return 0;
}
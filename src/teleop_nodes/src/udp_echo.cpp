#include <array>
#include <cstdio>

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

int main()
{
  const int socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (socket_fd < 0) {
    std::perror("socket");
    return 1;
  }

  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_port = htons(42420);
  local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

  if (bind(socket_fd, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) < 0) {
    std::perror("bind");
    close(socket_fd);
    return 1;
  }

  std::puts("UDP echo listening on 127.0.0.1:42420");

  constexpr std::size_t sample_size = 32;
  std::array<unsigned char, sample_size + 1> packet{};

  while (true) {
    sockaddr_in peer{};
    socklen_t peer_size = sizeof(peer);
    const auto received = recvfrom(
      socket_fd, packet.data(), packet.size(), 0,
      reinterpret_cast<sockaddr *>(&peer), &peer_size);

    if (received < 0) {
      std::perror("recvfrom");
      close(socket_fd);
      return 1;
    }
    if (received != static_cast<ssize_t>(sample_size)) {
      continue;
    }

    if (sendto(
        socket_fd, packet.data(), sample_size, 0,
        reinterpret_cast<const sockaddr *>(&peer), peer_size) < 0)
    {
      std::perror("sendto");
    }
  }
}
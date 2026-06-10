#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include <netinet/in.h>
#include <sys/types.h>

namespace hpom {

class UdpEndpoint {
 public:
  UdpEndpoint() = default;
  UdpEndpoint(const std::string& host, uint16_t port);

  const sockaddr* sockaddr_ptr() const;
  socklen_t sockaddr_len() const;
  std::string describe() const;

 private:
  sockaddr_in addr_{};
};

class UdpSocket {
 public:
  UdpSocket();
  explicit UdpSocket(int fd);
  ~UdpSocket();

  UdpSocket(const UdpSocket&) = delete;
  UdpSocket& operator=(const UdpSocket&) = delete;
  UdpSocket(UdpSocket&& other) noexcept;
  UdpSocket& operator=(UdpSocket&& other) noexcept;

  static UdpSocket bind_any(uint16_t port, bool nonblocking = false);
  static UdpSocket open();

  void set_nonblocking(bool enabled);
  void set_recv_timeout_ms(int timeout_ms);
  ssize_t send_to(const void* data, std::size_t size, const UdpEndpoint& endpoint) const;
  ssize_t recv(void* data, std::size_t size) const;

  int fd() const { return fd_; }
  bool valid() const { return fd_ >= 0; }

 private:
  void close_if_needed();

  int fd_ = -1;
};

}  // namespace hpom

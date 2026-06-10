#include "hpom/udp_socket.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <stdexcept>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <sstream>

namespace hpom {

namespace {

std::runtime_error socket_error(const std::string& prefix) {
  return std::runtime_error(prefix + ": " + std::strerror(errno));
}

}  // namespace

UdpEndpoint::UdpEndpoint(const std::string& host, uint16_t port) {
  addrinfo hints{};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_DGRAM;

  addrinfo* result = nullptr;
  const std::string service = std::to_string(port);
  const int rc = getaddrinfo(host.c_str(), service.c_str(), &hints, &result);
  if (rc != 0 || result == nullptr) {
    throw std::runtime_error("getaddrinfo(" + host + "): " + gai_strerror(rc));
  }
  addr_ = *reinterpret_cast<sockaddr_in*>(result->ai_addr);
  freeaddrinfo(result);
}

const sockaddr* UdpEndpoint::sockaddr_ptr() const {
  return reinterpret_cast<const sockaddr*>(&addr_);
}

socklen_t UdpEndpoint::sockaddr_len() const {
  return sizeof(addr_);
}

std::string UdpEndpoint::describe() const {
  char host[INET_ADDRSTRLEN] = {};
  inet_ntop(AF_INET, &addr_.sin_addr, host, sizeof(host));
  std::ostringstream out;
  out << host << ":" << ntohs(addr_.sin_port);
  return out.str();
}

UdpSocket::UdpSocket() = default;

UdpSocket::UdpSocket(int fd) : fd_(fd) {}

UdpSocket::~UdpSocket() {
  close_if_needed();
}

UdpSocket::UdpSocket(UdpSocket&& other) noexcept : fd_(other.fd_) {
  other.fd_ = -1;
}

UdpSocket& UdpSocket::operator=(UdpSocket&& other) noexcept {
  if (this != &other) {
    close_if_needed();
    fd_ = other.fd_;
    other.fd_ = -1;
  }
  return *this;
}

UdpSocket UdpSocket::open() {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    throw socket_error("socket");
  }
  return UdpSocket(fd);
}

UdpSocket UdpSocket::bind_any(uint16_t port, bool nonblocking) {
  UdpSocket sock = UdpSocket::open();
  int reuse = 1;
  if (setsockopt(sock.fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) != 0) {
    throw socket_error("setsockopt(SO_REUSEADDR)");
  }

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(port);
  if (::bind(sock.fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
    throw socket_error("bind UDP port " + std::to_string(port));
  }
  sock.set_nonblocking(nonblocking);
  return sock;
}

void UdpSocket::set_nonblocking(bool enabled) {
  const int flags = fcntl(fd_, F_GETFL, 0);
  if (flags < 0) {
    throw socket_error("fcntl(F_GETFL)");
  }
  const int next = enabled ? (flags | O_NONBLOCK) : (flags & ~O_NONBLOCK);
  if (fcntl(fd_, F_SETFL, next) != 0) {
    throw socket_error("fcntl(F_SETFL)");
  }
}

void UdpSocket::set_recv_timeout_ms(int timeout_ms) {
  timeval tv{};
  tv.tv_sec = timeout_ms / 1000;
  tv.tv_usec = (timeout_ms % 1000) * 1000;
  if (setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) != 0) {
    throw socket_error("setsockopt(SO_RCVTIMEO)");
  }
}

ssize_t UdpSocket::send_to(const void* data, std::size_t size, const UdpEndpoint& endpoint) const {
  return ::sendto(fd_, data, size, 0, endpoint.sockaddr_ptr(), endpoint.sockaddr_len());
}

ssize_t UdpSocket::recv(void* data, std::size_t size) const {
  return ::recvfrom(fd_, data, size, 0, nullptr, nullptr);
}

void UdpSocket::close_if_needed() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

}  // namespace hpom

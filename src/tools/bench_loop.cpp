#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "hpom/realtime.hpp"
#include "hpom/udp_socket.hpp"
#include "hpom/wire_protocol.hpp"

namespace {

struct Options {
  std::string target_host = "127.0.0.1";
  uint16_t state_port = hpom::kDefaultStatePort;
  uint16_t command_port = hpom::kDefaultCommandPort;
  hpom::RobotType robot_type = hpom::RobotType::kG1;
  std::size_t joint_count = hpom::default_joint_count(hpom::RobotType::kG1);
  double rate_hz = 500.0;
  double seconds = 10.0;
};

std::string require_value(int* index, int argc, char** argv) {
  if (*index + 1 >= argc) {
    throw std::invalid_argument(std::string("missing value for ") + argv[*index]);
  }
  ++(*index);
  return argv[*index];
}

void usage(const char* argv0) {
  std::cerr
      << "Usage: " << argv0 << " [options]\n"
      << "  --target-host HOST     hpom-live state endpoint host [127.0.0.1]\n"
      << "  --state-port PORT      hpom-live state port [46000]\n"
      << "  --command-port PORT    command listen port [46001]\n"
      << "  --robot g1|h1\n"
      << "  --joints N\n"
      << "  --rate-hz HZ\n"
      << "  --seconds S\n";
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      usage(argv[0]);
      std::exit(0);
    } else if (arg == "--target-host") {
      options.target_host = require_value(&i, argc, argv);
    } else if (arg == "--state-port") {
      options.state_port = static_cast<uint16_t>(std::stoi(require_value(&i, argc, argv)));
    } else if (arg == "--command-port") {
      options.command_port = static_cast<uint16_t>(std::stoi(require_value(&i, argc, argv)));
    } else if (arg == "--robot") {
      const std::string value = require_value(&i, argc, argv);
      options.robot_type = hpom::parse_robot_type(value.c_str());
      options.joint_count = hpom::default_joint_count(options.robot_type);
    } else if (arg == "--joints") {
      options.joint_count = static_cast<std::size_t>(std::stoul(require_value(&i, argc, argv)));
    } else if (arg == "--rate-hz") {
      options.rate_hz = std::stod(require_value(&i, argc, argv));
    } else if (arg == "--seconds") {
      options.seconds = std::stod(require_value(&i, argc, argv));
    } else {
      throw std::invalid_argument("unknown option: " + arg);
    }
  }
  return options;
}

uint64_t percentile(const std::vector<uint64_t>& values, double p) {
  if (values.empty()) return 0;
  const auto index = static_cast<std::size_t>((values.size() - 1) * p);
  return values[index];
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = parse_options(argc, argv);
    hpom::UdpSocket state_socket = hpom::UdpSocket::open();
    const hpom::UdpEndpoint state_endpoint(options.target_host, options.state_port);
    hpom::UdpSocket command_socket = hpom::UdpSocket::bind_any(options.command_port, true);

    std::unordered_map<uint64_t, uint64_t> send_times;
    std::vector<uint64_t> rtts;
    uint64_t sent = 0;
    uint64_t received = 0;
    uint64_t invalid = 0;
    const uint64_t period_ns = static_cast<uint64_t>(1'000'000'000.0 / options.rate_hz);
    const uint64_t stop_ns = hpom::monotonic_time_ns() + static_cast<uint64_t>(options.seconds * 1'000'000'000.0);
    uint64_t next_send_ns = hpom::monotonic_time_ns();

    while (hpom::monotonic_time_ns() < stop_ns) {
      hpom::RobotStatePayload state{};
      state.robot_type = static_cast<uint8_t>(options.robot_type);
      state.joint_count = static_cast<uint8_t>(options.joint_count);
      state.quaternion[0] = 1.0F;
      state.mode_pr = 0;
      state.mode_machine = 1;
      for (std::size_t i = 0; i < options.joint_count && i < hpom::kMaxJoints; ++i) {
        state.q[i] = 0.02F * static_cast<float>(i);
        state.dq[i] = 0.001F * static_cast<float>(sent);
      }
      const auto packet = hpom::make_packet(hpom::FrameType::kRobotState, ++sent, hpom::monotonic_time_ns(), state);
      state_socket.send_to(&packet, sizeof(packet), state_endpoint);
      send_times[packet.header.seq] = hpom::monotonic_time_ns();

      while (true) {
        hpom::WirePacket<hpom::PolicyCommandPayload> command{};
        const ssize_t n = command_socket.recv(&command, sizeof(command));
        if (n < 0) {
          if (errno == EAGAIN || errno == EWOULDBLOCK) break;
          throw std::runtime_error(std::string("recv command failed: ") + std::strerror(errno));
        }
        if (static_cast<std::size_t>(n) != sizeof(command) ||
            !hpom::validate_packet(command, hpom::FrameType::kPolicyCommand)) {
          ++invalid;
          continue;
        }
        const auto it = send_times.find(command.payload.ack_seq);
        if (it != send_times.end()) {
          rtts.push_back(hpom::monotonic_time_ns() - it->second);
          send_times.erase(it);
          ++received;
        }
      }

      next_send_ns += period_ns;
      hpom::sleep_until_ns(next_send_ns);
    }

    std::sort(rtts.begin(), rtts.end());
    std::cout << "sent=" << sent << " received=" << received << " invalid=" << invalid
              << " lost_or_late=" << send_times.size() << "\n";
    if (!rtts.empty()) {
      std::cout << "rtt_p50_us=" << percentile(rtts, 0.50) / 1000
                << " rtt_p95_us=" << percentile(rtts, 0.95) / 1000
                << " rtt_p99_us=" << percentile(rtts, 0.99) / 1000
                << " rtt_max_us=" << rtts.back() / 1000 << "\n";
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "hpom-bench-loop: " << e.what() << "\n";
    usage(argv[0]);
    return 1;
  }
}

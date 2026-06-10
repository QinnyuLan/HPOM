#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

#include "hpom/udp_socket.hpp"
#include "hpom/wire_protocol.hpp"

namespace {

std::atomic<bool> g_running{true};

void signal_handler(int) {
  g_running.store(false);
}

void usage(const char* argv0) {
  std::cerr << "Usage: " << argv0 << " [--state-port PORT]\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    uint16_t state_port = hpom::kDefaultStatePort;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") {
        usage(argv[0]);
        return 0;
      }
      if (arg == "--state-port" && i + 1 < argc) {
        state_port = static_cast<uint16_t>(std::stoi(argv[++i]));
      } else {
        throw std::invalid_argument("unknown option: " + arg);
      }
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    hpom::UdpSocket state_socket = hpom::UdpSocket::bind_any(state_port, false);
    state_socket.set_recv_timeout_ms(500);

    uint64_t last_seq = 0;
    uint64_t valid = 0;
    uint64_t dropped = 0;
    std::cout << "listening for HPOM state frames on UDP :" << state_port << "\n";

    while (g_running.load()) {
      hpom::WirePacket<hpom::RobotStatePayload> packet{};
      const ssize_t n = state_socket.recv(&packet, sizeof(packet));
      if (n < 0) {
        continue;
      }
      if (static_cast<std::size_t>(n) != sizeof(packet) ||
          !hpom::validate_packet(packet, hpom::FrameType::kRobotState)) {
        std::cerr << "invalid state frame bytes=" << n << "\n";
        continue;
      }
      if (last_seq != 0 && packet.header.seq != last_seq + 1) {
        dropped += packet.header.seq - last_seq - 1;
      }
      last_seq = packet.header.seq;
      ++valid;
      if (valid % 100 == 1) {
        const auto robot = static_cast<hpom::RobotType>(packet.payload.robot_type);
        std::cout << "seq=" << packet.header.seq
                  << " robot=" << hpom::robot_type_name(robot)
                  << " joints=" << static_cast<int>(packet.payload.joint_count)
                  << " mode_machine=" << static_cast<int>(packet.payload.mode_machine)
                  << " rpy=[" << packet.payload.rpy[0] << ","
                  << packet.payload.rpy[1] << "," << packet.payload.rpy[2] << "]"
                  << " dropped=" << dropped << "\n";
      }
    }

    std::cout << "valid=" << valid << " dropped=" << dropped << "\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "hpom-smoke-live: " << e.what() << "\n";
    usage(argv[0]);
    return 1;
  }
}

#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include <unistd.h>

#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "hpom/deploy_profile.hpp"
#include "hpom/realtime.hpp"
#include "hpom/udp_socket.hpp"
#include "hpom/wire_protocol.hpp"

namespace {

using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using LowState = unitree_hg::msg::dds_::LowState_;

std::atomic<bool> g_running{true};

constexpr const char* kLowCmdTopic = "rt/lowcmd";
constexpr const char* kLowStateTopic = "rt/lowstate";

struct Options {
  std::string network_interface;
  std::string policy_host = "host.docker.internal";
  uint16_t state_port = hpom::kDefaultStatePort;
  uint16_t command_port = hpom::kDefaultCommandPort;
  hpom::RobotType robot_type = hpom::RobotType::kG1;
  std::size_t joint_count = hpom::default_joint_count(hpom::RobotType::kG1);
  std::string profile = "auto";
  double write_rate_hz = 500.0;
  int watchdog_ms = 20;
  bool enable_motors = false;
  bool release_motion_service = true;
  bool validate_unitree_crc = true;
};

uint32_t unitree_crc32_core(uint32_t* ptr, uint32_t len) {
  uint32_t xbit = 0;
  uint32_t data = 0;
  uint32_t crc32 = 0xFFFFFFFFU;
  const uint32_t polynomial = 0x04c11db7U;
  for (uint32_t i = 0; i < len; i++) {
    xbit = 1U << 31U;
    data = ptr[i];
    for (uint32_t bits = 0; bits < 32; bits++) {
      if (crc32 & 0x80000000U) {
        crc32 <<= 1U;
        crc32 ^= polynomial;
      } else {
        crc32 <<= 1U;
      }
      if (data & xbit) {
        crc32 ^= polynomial;
      }
      xbit >>= 1U;
    }
  }
  return crc32;
}

std::string require_value(int* index, int argc, char** argv) {
  if (*index + 1 >= argc) {
    throw std::invalid_argument(std::string("missing value for ") + argv[*index]);
  }
  ++(*index);
  return argv[*index];
}

void usage(const char* argv0) {
  std::cerr
      << "Usage: " << argv0 << " --network-interface IFACE [options]\n"
      << "  --policy-host HOST           Mac policy host [host.docker.internal]\n"
      << "  --state-port PORT            UDP state destination port [46000]\n"
      << "  --command-port PORT          UDP command listen port [46001]\n"
      << "  --robot g1|h1                Robot profile [g1]\n"
      << "  --joints N                   Joint count override\n"
      << "  --profile NAME               Deploy profile [auto]\n"
      << "  --write-rate-hz HZ           LowCmd writer rate [500]\n"
      << "  --watchdog-ms MS             Command freshness limit [20]\n"
      << "  --enable-motors              Permit writes to rt/lowcmd\n"
      << "  --no-release-motion-service  Skip MotionSwitcher ReleaseMode calls\n"
      << "  --no-unitree-crc-check       Forward LowState even when SDK CRC check fails\n";
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      usage(argv[0]);
      std::exit(0);
    } else if (arg == "--network-interface") {
      options.network_interface = require_value(&i, argc, argv);
    } else if (arg == "--policy-host") {
      options.policy_host = require_value(&i, argc, argv);
    } else if (arg == "--state-port") {
      options.state_port = static_cast<uint16_t>(std::stoi(require_value(&i, argc, argv)));
    } else if (arg == "--command-port") {
      options.command_port = static_cast<uint16_t>(std::stoi(require_value(&i, argc, argv)));
    } else if (arg == "--robot") {
      const std::string value = require_value(&i, argc, argv);
      options.robot_type = hpom::parse_robot_type(value.c_str());
      if (options.robot_type == hpom::RobotType::kUnknown) {
        throw std::invalid_argument("unsupported robot: " + value);
      }
      options.joint_count = hpom::default_joint_count(options.robot_type);
    } else if (arg == "--joints") {
      options.joint_count = static_cast<std::size_t>(std::stoul(require_value(&i, argc, argv)));
    } else if (arg == "--profile") {
      options.profile = require_value(&i, argc, argv);
    } else if (arg == "--write-rate-hz") {
      options.write_rate_hz = std::stod(require_value(&i, argc, argv));
    } else if (arg == "--watchdog-ms") {
      options.watchdog_ms = std::stoi(require_value(&i, argc, argv));
    } else if (arg == "--enable-motors") {
      options.enable_motors = true;
    } else if (arg == "--no-release-motion-service") {
      options.release_motion_service = false;
    } else if (arg == "--no-unitree-crc-check") {
      options.validate_unitree_crc = false;
    } else {
      throw std::invalid_argument("unknown option: " + arg);
    }
  }
  if (options.network_interface.empty()) {
    throw std::invalid_argument("--network-interface is required for Unitree DDS");
  }
  if (options.joint_count == 0 || options.joint_count > hpom::kMaxJoints) {
    throw std::invalid_argument("joint count must be in 1..35");
  }
  return options;
}

void signal_handler(int) {
  g_running.store(false);
}

class Sdk2Bridge {
 public:
  explicit Sdk2Bridge(Options options)
      : options_(std::move(options)),
        profile_(hpom::load_deploy_profile(options_.profile, options_.robot_type, options_.joint_count)),
        state_socket_(hpom::UdpSocket::open()),
        policy_state_endpoint_(options_.policy_host, options_.state_port),
        command_socket_(hpom::UdpSocket::bind_any(options_.command_port, true)) {}

  void run() {
    std::string rt_message;
    hpom::configure_process_realtime(&rt_message);
    hpom::configure_current_thread_realtime("sdk2-bridge-main", 80, &rt_message);
    if (!rt_message.empty()) {
      std::cerr << "realtime warning: " << rt_message << "\n";
    }

    unitree::robot::ChannelFactory::Instance()->Init(0, options_.network_interface);

    if (options_.release_motion_service) {
      release_motion_service();
    }

    lowcmd_publisher_.reset(new unitree::robot::ChannelPublisher<LowCmd>(kLowCmdTopic));
    lowcmd_publisher_->InitChannel();

    lowstate_subscriber_.reset(new unitree::robot::ChannelSubscriber<LowState>(kLowStateTopic));
    lowstate_subscriber_->InitChannel(
        std::bind(&Sdk2Bridge::low_state_handler, this, std::placeholders::_1), 1);

    std::cout << "hpom-sdk2-bridge iface=" << options_.network_interface
              << " policy=" << policy_state_endpoint_.describe()
              << " command_port=" << options_.command_port
              << " robot=" << hpom::robot_type_name(options_.robot_type)
              << " joints=" << profile_.joint_count
              << " profile=" << profile_.name
              << " motor_writes=" << (options_.enable_motors ? "enabled" : "disabled")
              << "\n";

    std::thread receiver(&Sdk2Bridge::command_receiver_loop, this);
    std::thread writer(&Sdk2Bridge::low_command_writer_loop, this);

    uint64_t last_report = hpom::monotonic_time_ns();
    while (g_running.load()) {
      hpom::sleep_for_ns(100'000'000ULL);
      const uint64_t now = hpom::monotonic_time_ns();
      if (now - last_report > 1'000'000'000ULL) {
        std::cout << "state_frames=" << state_frames_.exchange(0)
                  << " commands=" << commands_.exchange(0)
                  << " writes=" << writes_.exchange(0)
                  << " watchdog_blocks=" << watchdog_blocks_.exchange(0)
                  << "\n";
        last_report = now;
      }
    }

    receiver.join();
    writer.join();
  }

 private:
  void release_motion_service() {
    unitree::robot::b2::MotionSwitcherClient msc;
    msc.SetTimeout(5.0F);
    msc.Init();

    for (int attempt = 0; attempt < 10 && g_running.load(); ++attempt) {
      std::string form;
      std::string name;
      const int32_t ret = msc.CheckMode(form, name);
      if (ret != 0) {
        std::cerr << "MotionSwitcher CheckMode failed ret=" << ret << "\n";
        return;
      }
      if (name.empty()) {
        std::cout << "motion service already released\n";
        return;
      }
      std::cout << "releasing motion service: " << name << "\n";
      const int32_t release_ret = msc.ReleaseMode();
      if (release_ret != 0) {
        std::cerr << "MotionSwitcher ReleaseMode failed ret=" << release_ret << "\n";
      }
      sleep(1);
    }
  }

  void low_state_handler(const void* message) {
    LowState low_state = *static_cast<const LowState*>(message);
    if (options_.validate_unitree_crc) {
      const uint32_t expected = unitree_crc32_core(reinterpret_cast<uint32_t*>(&low_state),
                                                  (sizeof(LowState) >> 2U) - 1U);
      if (low_state.crc() != expected) {
        std::cerr << "warning: dropped LowState with invalid Unitree CRC\n";
        return;
      }
    }

    mode_pr_.store(low_state.mode_pr());
    mode_machine_.store(low_state.mode_machine());

    hpom::RobotStatePayload payload{};
    payload.robot_type = static_cast<uint8_t>(options_.robot_type);
    payload.joint_count = static_cast<uint8_t>(profile_.joint_count);
    payload.mode_pr = low_state.mode_pr();
    payload.mode_machine = low_state.mode_machine();
    payload.tick = low_state.tick();
    payload.source_timestamp_ns = hpom::monotonic_time_ns();

    const auto& imu = low_state.imu_state();
    for (std::size_t i = 0; i < 4; ++i) payload.quaternion[i] = imu.quaternion()[i];
    for (std::size_t i = 0; i < 3; ++i) {
      payload.gyroscope[i] = imu.gyroscope()[i];
      payload.accelerometer[i] = imu.accelerometer()[i];
      payload.rpy[i] = imu.rpy()[i];
    }
    for (std::size_t policy_index = 0; policy_index < profile_.joint_count && policy_index < hpom::kMaxJoints;
         ++policy_index) {
      const std::size_t native_index = static_cast<std::size_t>(profile_.joint_ids_map[policy_index]);
      payload.q[policy_index] = low_state.motor_state()[native_index].q();
      payload.dq[policy_index] = low_state.motor_state()[native_index].dq();
      payload.tau_est[policy_index] = low_state.motor_state()[native_index].tau_est();
      payload.error_flags |= low_state.motor_state()[native_index].motorstate();
    }

    const auto packet = hpom::make_packet(hpom::FrameType::kRobotState, ++state_seq_,
                                          hpom::monotonic_time_ns(), payload);
    const ssize_t sent = state_socket_.send_to(&packet, sizeof(packet), policy_state_endpoint_);
    if (sent == static_cast<ssize_t>(sizeof(packet))) {
      ++state_frames_;
    }
  }

  void command_receiver_loop() {
    hpom::configure_current_thread_realtime("hpom-cmd-rx", 75, nullptr);
    while (g_running.load()) {
      hpom::WirePacket<hpom::PolicyCommandPayload> packet{};
      const ssize_t n = command_socket_.recv(&packet, sizeof(packet));
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          hpom::sleep_for_ns(250'000ULL);
          continue;
        }
        std::cerr << "command recv failed: " << std::strerror(errno) << "\n";
        hpom::sleep_for_ns(1'000'000ULL);
        continue;
      }
      if (static_cast<std::size_t>(n) != sizeof(packet) ||
          !hpom::validate_packet(packet, hpom::FrameType::kPolicyCommand)) {
        std::cerr << "warning: dropped invalid policy command bytes=" << n << "\n";
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(command_mutex_);
        latest_command_ = packet.payload;
        latest_command_time_ns_ = hpom::monotonic_time_ns();
        have_command_ = true;
      }
      ++commands_;
    }
  }

  void low_command_writer_loop() {
    hpom::configure_current_thread_realtime("hpom-lowcmd", 85, nullptr);
    const uint64_t period_ns = static_cast<uint64_t>(1'000'000'000.0 / options_.write_rate_hz);
    const uint64_t watchdog_ns = static_cast<uint64_t>(options_.watchdog_ms) * 1'000'000ULL;
    uint64_t next_ns = hpom::monotonic_time_ns();

    while (g_running.load()) {
      hpom::PolicyCommandPayload command{};
      bool have_fresh_command = false;
      {
        std::lock_guard<std::mutex> lock(command_mutex_);
        const uint64_t now = hpom::monotonic_time_ns();
        have_fresh_command = have_command_ && (now - latest_command_time_ns_ <= watchdog_ns);
        command = latest_command_;
      }

      const bool permitted = options_.enable_motors && have_fresh_command && command.enable != 0 && command.estop == 0;
      if (permitted) {
        write_low_command(command);
      } else if (have_command_) {
        ++watchdog_blocks_;
      }

      next_ns += period_ns;
      hpom::sleep_until_ns(next_ns);
    }
  }

  void write_low_command(const hpom::PolicyCommandPayload& command) {
    LowCmd low_cmd{};
    low_cmd.mode_pr() = command.mode_pr;
    low_cmd.mode_machine() = command.mode_machine != 0 ? command.mode_machine : mode_machine_.load();

    const std::size_t joints = std::min<std::size_t>(profile_.joint_count, hpom::kMaxJoints);
    for (std::size_t i = 0; i < joints; ++i) {
      const std::size_t native_index = static_cast<std::size_t>(profile_.joint_ids_map[i]);
      auto& motor = low_cmd.motor_cmd()[native_index];
      motor.mode() = 1;
      motor.q() = command.q_des[i];
      motor.dq() = command.dq_des[i];
      motor.tau() = command.tau_ff[i];
      motor.kp() = command.kp[i];
      motor.kd() = command.kd[i];
    }
    for (std::size_t i = 0; i < hpom::kMaxJoints; ++i) {
      if (profile_.inverse_joint_ids_map.size() > i && profile_.inverse_joint_ids_map[i] >= 0) {
        continue;
      }
      low_cmd.motor_cmd()[i].mode() = 0;
    }

    low_cmd.crc() = unitree_crc32_core(reinterpret_cast<uint32_t*>(&low_cmd), (sizeof(LowCmd) >> 2U) - 1U);
    lowcmd_publisher_->Write(low_cmd);
    ++writes_;
  }

  Options options_;
  hpom::DeployProfile profile_;
  hpom::UdpSocket state_socket_;
  hpom::UdpEndpoint policy_state_endpoint_;
  hpom::UdpSocket command_socket_;
  unitree::robot::ChannelPublisherPtr<LowCmd> lowcmd_publisher_;
  unitree::robot::ChannelSubscriberPtr<LowState> lowstate_subscriber_;

  std::mutex command_mutex_;
  hpom::PolicyCommandPayload latest_command_{};
  uint64_t latest_command_time_ns_ = 0;
  bool have_command_ = false;

  std::atomic<uint64_t> state_seq_{0};
  std::atomic<uint8_t> mode_pr_{0};
  std::atomic<uint8_t> mode_machine_{0};
  std::atomic<uint64_t> state_frames_{0};
  std::atomic<uint64_t> commands_{0};
  std::atomic<uint64_t> writes_{0};
  std::atomic<uint64_t> watchdog_blocks_{0};
};

}  // namespace

int main(int argc, char** argv) {
  try {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    Sdk2Bridge bridge(parse_options(argc, argv));
    bridge.run();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "hpom-sdk2-bridge: " << e.what() << "\n";
    usage(argv[0]);
    return 1;
  }
}

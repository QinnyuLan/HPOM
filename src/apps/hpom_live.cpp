#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

#include "hpom/deploy_profile.hpp"
#include "hpom/policy_engine.hpp"
#include "hpom/policy_runtime.hpp"
#include "hpom/realtime.hpp"
#include "hpom/udp_socket.hpp"
#include "hpom/wire_protocol.hpp"

namespace {

std::atomic<bool> g_running{true};

struct Options {
  std::string model_path;
  std::string bridge_host = "127.0.0.1";
  uint16_t state_port = hpom::kDefaultStatePort;
  uint16_t command_port = hpom::kDefaultCommandPort;
  hpom::RobotType robot_type = hpom::RobotType::kG1;
  std::size_t joint_count = hpom::default_joint_count(hpom::RobotType::kG1);
  std::string profile = "auto";
  double rate_hz = 500.0;
  double policy_rate_hz = 0.0;
  bool enable_motors = false;
  bool prefer_coreml = true;
  bool force_cpu = false;
  hpom::ActionMode action_mode = hpom::ActionMode::kPosition;
  float cmd_vx = 0.0F;
  float cmd_vy = 0.0F;
  float cmd_wz = 0.0F;
  float action_scale = 1.0F;
  float default_kp = -1.0F;
  float default_kd = -1.0F;
  float max_abs_q = 6.28F;
  float max_position_step = 0.35F;
};

void usage(const char* argv0) {
  std::cerr
      << "Usage: " << argv0 << " [options]\n"
      << "  --model PATH                 ONNX model path; omitted means zero-action/default-pose fallback\n"
      << "  --bridge-host HOST           SDK2 bridge command endpoint host [127.0.0.1]\n"
      << "  --state-port PORT            UDP state listen port [46000]\n"
      << "  --command-port PORT          UDP command destination port [46001]\n"
      << "  --robot g1|h1                Robot profile [g1]\n"
      << "  --joints N                   Joint count override\n"
      << "  --profile NAME               Deploy profile [auto]\n"
      << "  --rate-hz HZ                 Expected state / command rate [500]\n"
      << "  --policy-rate-hz HZ          Policy inference rate; profile default when omitted\n"
      << "  --enable-motors              Allow command.enable=1 in outgoing frames\n"
      << "  --cpu                        Force ONNX Runtime CPU EP\n"
      << "  --no-coreml                  Do not request CoreML EP\n"
      << "  --action-mode position|delta|full\n"
      << "  --cmd-vx VALUE               Velocity command x for deploy-style observations\n"
      << "  --cmd-vy VALUE               Velocity command y for deploy-style observations\n"
      << "  --cmd-wz VALUE               Velocity yaw for deploy-style observations\n"
      << "  --action-scale VALUE\n"
      << "  --default-kp VALUE           Override per-joint stiffness with one scalar\n"
      << "  --default-kd VALUE           Override per-joint damping with one scalar\n"
      << "  --max-abs-q-rad VALUE\n"
      << "  --max-position-step-rad VALUE\n";
}

std::string require_value(int* index, int argc, char** argv) {
  if (*index + 1 >= argc) {
    throw std::invalid_argument(std::string("missing value for ") + argv[*index]);
  }
  ++(*index);
  return argv[*index];
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      usage(argv[0]);
      std::exit(0);
    } else if (arg == "--model") {
      options.model_path = require_value(&i, argc, argv);
    } else if (arg == "--bridge-host") {
      options.bridge_host = require_value(&i, argc, argv);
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
    } else if (arg == "--rate-hz") {
      options.rate_hz = std::stod(require_value(&i, argc, argv));
    } else if (arg == "--policy-rate-hz") {
      options.policy_rate_hz = std::stod(require_value(&i, argc, argv));
    } else if (arg == "--enable-motors") {
      options.enable_motors = true;
    } else if (arg == "--cpu") {
      options.force_cpu = true;
      options.prefer_coreml = false;
    } else if (arg == "--no-coreml") {
      options.prefer_coreml = false;
    } else if (arg == "--action-mode") {
      options.action_mode = hpom::parse_action_mode(require_value(&i, argc, argv));
    } else if (arg == "--cmd-vx") {
      options.cmd_vx = std::stof(require_value(&i, argc, argv));
    } else if (arg == "--cmd-vy") {
      options.cmd_vy = std::stof(require_value(&i, argc, argv));
    } else if (arg == "--cmd-wz") {
      options.cmd_wz = std::stof(require_value(&i, argc, argv));
    } else if (arg == "--action-scale") {
      options.action_scale = std::stof(require_value(&i, argc, argv));
    } else if (arg == "--default-kp") {
      options.default_kp = std::stof(require_value(&i, argc, argv));
    } else if (arg == "--default-kd") {
      options.default_kd = std::stof(require_value(&i, argc, argv));
    } else if (arg == "--max-abs-q-rad") {
      options.max_abs_q = std::stof(require_value(&i, argc, argv));
    } else if (arg == "--max-position-step-rad") {
      options.max_position_step = std::stof(require_value(&i, argc, argv));
    } else {
      throw std::invalid_argument("unknown option: " + arg);
    }
  }
  if (options.joint_count == 0 || options.joint_count > hpom::kMaxJoints) {
    throw std::invalid_argument("joint count must be in 1..35");
  }
  if (options.rate_hz <= 0.0) {
    throw std::invalid_argument("rate must be positive");
  }
  if (options.policy_rate_hz < 0.0) {
    throw std::invalid_argument("policy rate must be non-negative");
  }
  return options;
}

void signal_handler(int) {
  g_running.store(false);
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = parse_options(argc, argv);
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    std::string rt_message;
    hpom::configure_process_realtime(&rt_message);
    hpom::configure_current_thread_realtime("hpom-live", 80, &rt_message);
    if (!rt_message.empty()) {
      std::cerr << "realtime warning: " << rt_message << "\n";
    }

    const hpom::DeployProfile profile =
        hpom::load_deploy_profile(options.profile, options.robot_type, options.joint_count);

    hpom::PolicyEngineConfig config;
    config.model_path = options.model_path;
    config.prefer_coreml = options.prefer_coreml;
    config.force_cpu = options.force_cpu;
    config.robot_type = options.robot_type;
    config.joint_count = profile.joint_count;

    hpom::PolicyLoopConfig loop_config;
    loop_config.profile = profile;
    loop_config.action_mode = options.action_mode;
    loop_config.action_scale = options.action_scale;
    loop_config.default_kp = options.default_kp;
    loop_config.default_kd = options.default_kd;
    loop_config.max_abs_q = options.max_abs_q;
    loop_config.max_position_step = options.max_position_step;
    loop_config.motion_command = {options.cmd_vx, options.cmd_vy, options.cmd_wz};
    loop_config.policy_dt =
        options.policy_rate_hz > 0.0 ? (1.0 / options.policy_rate_hz) : profile.policy_step_dt;

    hpom::PolicyLoop policy(hpom::create_policy_engine(config), loop_config);
    std::cout << "hpom-live robot=" << hpom::robot_type_name(options.robot_type)
              << " joints=" << profile.joint_count
              << " profile=" << profile.name
              << " backend=" << policy.backend_name()
              << " action_mode=" << hpom::action_mode_name(options.action_mode)
              << " policy_rate_hz=" << policy.policy_rate_hz()
              << " obs_dim=" << policy.observation_size()
              << " act_dim=" << policy.action_size()
              << " motors=" << (options.enable_motors ? "enabled" : "disabled")
              << "\n";

    hpom::UdpSocket state_socket = hpom::UdpSocket::bind_any(options.state_port, false);
    state_socket.set_recv_timeout_ms(100);
    hpom::UdpSocket command_socket = hpom::UdpSocket::open();
    const hpom::UdpEndpoint bridge_command_endpoint(options.bridge_host, options.command_port);

    uint64_t command_seq = 0;
    uint64_t frames = 0;
    uint64_t deadline_misses = 0;
    uint64_t policy_steps = 0;
    uint64_t last_report_ns = hpom::monotonic_time_ns();
    const uint64_t period_ns = static_cast<uint64_t>(1'000'000'000.0 / options.rate_hz);
    uint64_t last_inference_latency_ns = 0;

    while (g_running.load()) {
      hpom::WirePacket<hpom::RobotStatePayload> state_packet{};
      const ssize_t n = state_socket.recv(&state_packet, sizeof(state_packet));
      if (n < 0) {
        continue;
      }
      if (static_cast<std::size_t>(n) != sizeof(state_packet) ||
          !hpom::validate_packet(state_packet, hpom::FrameType::kRobotState)) {
        std::cerr << "warning: dropped invalid state frame of " << n << " bytes\n";
        continue;
      }

      const uint64_t loop_start_ns = hpom::monotonic_time_ns();
      hpom::PolicyCommandPayload command{};
      bool ran_inference = false;
      if (!policy.update(state_packet.payload, loop_start_ns, &command, &last_inference_latency_ns,
                         &ran_inference)) {
        command = hpom::PolicyCommandPayload{};
        command.robot_type = static_cast<uint8_t>(profile.robot_type);
        command.joint_count = static_cast<uint8_t>(profile.joint_count);
        command.enable = 0;
        command.estop = 1;
      } else {
        command.ack_seq = state_packet.header.seq;
        command.enable = options.enable_motors ? 1 : 0;
        command.estop = 0;
        if (ran_inference) {
          ++policy_steps;
        }
      }

      const auto command_packet = hpom::make_packet(hpom::FrameType::kPolicyCommand, ++command_seq,
                                                   hpom::monotonic_time_ns(), command);
      const ssize_t sent = command_socket.send_to(&command_packet, sizeof(command_packet), bridge_command_endpoint);
      if (sent != static_cast<ssize_t>(sizeof(command_packet))) {
        std::cerr << "warning: command send failed\n";
      }

      const uint64_t elapsed_ns = hpom::monotonic_time_ns() - loop_start_ns;
      if (elapsed_ns > period_ns) {
        ++deadline_misses;
      }
      ++frames;

      const uint64_t now_ns = hpom::monotonic_time_ns();
      if (now_ns - last_report_ns > 1'000'000'000ULL) {
        std::cout << "frames=" << frames
                  << " policy_steps=" << policy_steps
                  << " deadline_misses=" << deadline_misses
                  << " last_latency_us=" << (elapsed_ns / 1000)
                  << " last_infer_us=" << (last_inference_latency_ns / 1000)
                  << " last_state_seq=" << state_packet.header.seq
                  << "\n";
        frames = 0;
        deadline_misses = 0;
        policy_steps = 0;
        last_report_ns = now_ns;
      }
    }

    hpom::PolicyCommandPayload stop{};
    stop.robot_type = static_cast<uint8_t>(options.robot_type);
    stop.joint_count = static_cast<uint8_t>(profile.joint_count);
    stop.enable = 0;
    stop.estop = 1;
    const auto stop_packet = hpom::make_packet(hpom::FrameType::kPolicyCommand, ++command_seq,
                                              hpom::monotonic_time_ns(), stop);
    command_socket.send_to(&stop_packet, sizeof(stop_packet), bridge_command_endpoint);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "hpom-live: " << e.what() << "\n";
    usage(argv[0]);
    return 1;
  }
}

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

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
  int policy_timeout_ms = 60;
  int state_timeout_ms = 100;
  bool enable_motors = false;
  bool prefer_coreml = true;
  bool force_cpu = false;
  bool sonic_encoder_force_cpu = false;
  bool coreml_require_static_shapes = true;
  bool coreml_enable_on_subgraphs = false;
  bool coreml_create_mlprogram = false;
  bool coreml_use_model_cache = false;
  std::string coreml_compute_units;
  std::string coreml_cache_dir;
  hpom::ActionMode action_mode = hpom::ActionMode::kPosition;
  hpom::ObservationMode observation_mode = hpom::ObservationMode::kDeploy;
  hpom::SonicReferenceMode sonic_reference_mode = hpom::SonicReferenceMode::kG1;
  std::string sonic_reference_path;
  std::string sonic_encoder_path;
  bool sonic_allow_zero_token = false;
  float sonic_reference_amplitude = 0.0F;
  float sonic_reference_frequency_hz = 0.5F;
  float sonic_motion_rate_hz = 50.0F;
  float cmd_vx = 0.0F;
  float cmd_vy = 0.0F;
  float cmd_wz = 0.0F;
  float action_scale = 1.0F;
  float default_kp = -1.0F;
  float default_kd = -1.0F;
  float max_abs_q = 6.28F;
  float max_position_step = 0.0F;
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
      << "  --policy-timeout-ms MS       Stop refreshing commands if policy stalls [60]\n"
      << "  --state-timeout-ms MS        Stop policy updates if state stream stalls [100]\n"
      << "  --enable-motors              Allow command.enable=1 in outgoing frames\n"
      << "  --cpu                        Force ONNX Runtime CPU EP\n"
      << "  --no-coreml                  Do not request CoreML EP\n"
      << "  --coreml-compute-units VALUE CoreML units: default|cpu|cpu-gpu|ane [default]\n"
      << "  --coreml-cache-dir PATH      Persist converted CoreML subgraphs; disabled when omitted\n"
      << "  --coreml-no-cache            Disable CoreML model cache if enabled elsewhere\n"
      << "  --coreml-no-static-shapes    Allow dynamic-shape CoreML subgraphs\n"
      << "  --coreml-enable-subgraphs    Allow CoreML on nested subgraphs\n"
      << "  --coreml-mlprogram           Create MLProgram instead of NeuralNetwork\n"
      << "  --action-mode position|delta|full\n"
      << "  --observation-mode deploy|sonic\n"
      << "  --sonic-encoder PATH         SONIC encoder ONNX path\n"
      << "  --sonic-encoder-cpu          Run SONIC encoder on CPU while decoder keeps requested EP\n"
      << "  --sonic-reference PATH       Reference motion path; reserved for external loaders\n"
      << "  --sonic-reference-mode g1|teleop|smpl\n"
      << "  --sonic-allow-zero-token     Let SONIC run without encoder, using a zero token\n"
      << "  --sonic-reference-amplitude VALUE\n"
      << "  --sonic-reference-frequency-hz VALUE\n"
      << "  --sonic-motion-rate-hz VALUE\n"
      << "  --cmd-vx VALUE               Velocity command x for deploy-style observations\n"
      << "  --cmd-vy VALUE               Velocity command y for deploy-style observations\n"
      << "  --cmd-wz VALUE               Velocity yaw for deploy-style observations\n"
      << "  --action-scale VALUE\n"
      << "  --default-kp VALUE           Override per-joint stiffness with one scalar\n"
      << "  --default-kd VALUE           Override per-joint damping with one scalar\n"
      << "  --max-abs-q-rad VALUE\n"
      << "  --max-position-step-rad VALUE Clamp per-policy-step q_des changes; 0 disables [0]\n";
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
    } else if (arg == "--policy-timeout-ms") {
      options.policy_timeout_ms = std::stoi(require_value(&i, argc, argv));
    } else if (arg == "--state-timeout-ms") {
      options.state_timeout_ms = std::stoi(require_value(&i, argc, argv));
    } else if (arg == "--enable-motors") {
      options.enable_motors = true;
    } else if (arg == "--cpu") {
      options.force_cpu = true;
      options.prefer_coreml = false;
    } else if (arg == "--no-coreml") {
      options.prefer_coreml = false;
    } else if (arg == "--coreml-compute-units") {
      options.coreml_compute_units = require_value(&i, argc, argv);
    } else if (arg == "--coreml-cache-dir") {
      options.coreml_cache_dir = require_value(&i, argc, argv);
      options.coreml_use_model_cache = true;
    } else if (arg == "--coreml-no-cache") {
      options.coreml_use_model_cache = false;
    } else if (arg == "--coreml-no-static-shapes") {
      options.coreml_require_static_shapes = false;
    } else if (arg == "--coreml-enable-subgraphs") {
      options.coreml_enable_on_subgraphs = true;
    } else if (arg == "--coreml-mlprogram") {
      options.coreml_create_mlprogram = true;
    } else if (arg == "--action-mode") {
      options.action_mode = hpom::parse_action_mode(require_value(&i, argc, argv));
    } else if (arg == "--observation-mode") {
      options.observation_mode = hpom::parse_observation_mode(require_value(&i, argc, argv));
    } else if (arg == "--sonic-encoder") {
      options.sonic_encoder_path = require_value(&i, argc, argv);
    } else if (arg == "--sonic-encoder-cpu") {
      options.sonic_encoder_force_cpu = true;
    } else if (arg == "--sonic-reference") {
      options.sonic_reference_path = require_value(&i, argc, argv);
    } else if (arg == "--sonic-reference-mode") {
      options.sonic_reference_mode = hpom::parse_sonic_reference_mode(require_value(&i, argc, argv));
    } else if (arg == "--sonic-allow-zero-token") {
      options.sonic_allow_zero_token = true;
    } else if (arg == "--sonic-reference-amplitude") {
      options.sonic_reference_amplitude = std::stof(require_value(&i, argc, argv));
    } else if (arg == "--sonic-reference-frequency-hz") {
      options.sonic_reference_frequency_hz = std::stof(require_value(&i, argc, argv));
    } else if (arg == "--sonic-motion-rate-hz") {
      options.sonic_motion_rate_hz = std::stof(require_value(&i, argc, argv));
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
  if (options.policy_timeout_ms <= 0) {
    throw std::invalid_argument("policy timeout must be positive");
  }
  if (options.state_timeout_ms <= 0) {
    throw std::invalid_argument("state timeout must be positive");
  }
  if (options.sonic_motion_rate_hz <= 0.0F) {
    throw std::invalid_argument("SONIC motion rate must be positive");
  }
  if (options.sonic_reference_frequency_hz < 0.0F) {
    throw std::invalid_argument("SONIC reference frequency must be non-negative");
  }
  return options;
}

void signal_handler(int) {
  g_running.store(false);
}

struct RuntimeShared {
  std::mutex mutex;
  bool have_state = false;
  hpom::RobotStatePayload latest_state{};
  uint64_t latest_state_seq = 0;
  uint64_t latest_state_receive_ns = 0;

  bool have_command = false;
  hpom::PolicyCommandPayload latest_command{};
  uint64_t latest_command_update_ns = 0;

  std::atomic<uint64_t> io_ticks{0};
  std::atomic<uint64_t> states{0};
  std::atomic<uint64_t> invalid_states{0};
  std::atomic<uint64_t> commands_sent{0};
  std::atomic<uint64_t> command_stale_skips{0};
  std::atomic<uint64_t> deadline_misses{0};
  std::atomic<uint64_t> policy_steps{0};
  std::atomic<uint64_t> policy_errors{0};
  std::atomic<uint64_t> state_stale_skips{0};
  std::atomic<uint64_t> last_inference_latency_ns{0};
  std::atomic<uint64_t> last_state_seq{0};
};

hpom::PolicyCommandPayload make_stop_command(hpom::RobotType robot_type, std::size_t joint_count) {
  hpom::PolicyCommandPayload stop{};
  stop.robot_type = static_cast<uint8_t>(robot_type);
  stop.joint_count = static_cast<uint8_t>(joint_count);
  stop.enable = 0;
  stop.estop = 1;
  return stop;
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
    config.engine_name = "hpom-policy";
    config.prefer_coreml = options.prefer_coreml;
    config.force_cpu = options.force_cpu;
    config.coreml_require_static_shapes = options.coreml_require_static_shapes;
    config.coreml_enable_on_subgraphs = options.coreml_enable_on_subgraphs;
    config.coreml_create_mlprogram = options.coreml_create_mlprogram;
    config.coreml_use_model_cache = options.coreml_use_model_cache;
    config.coreml_compute_units = options.coreml_compute_units;
    config.coreml_cache_dir = options.coreml_cache_dir;
    config.robot_type = options.robot_type;
    config.joint_count = profile.joint_count;

    hpom::PolicyLoopConfig loop_config;
    loop_config.profile = profile;
    loop_config.observation_mode = options.observation_mode;
    loop_config.action_mode = options.action_mode;
    loop_config.action_scale = options.action_scale;
    loop_config.default_kp = options.default_kp;
    loop_config.default_kd = options.default_kd;
    loop_config.max_abs_q = options.max_abs_q;
    loop_config.max_position_step = options.max_position_step;
    loop_config.motion_command = {options.cmd_vx, options.cmd_vy, options.cmd_wz};
    loop_config.policy_dt =
        options.policy_rate_hz > 0.0 ? (1.0 / options.policy_rate_hz) : profile.policy_step_dt;
    loop_config.infer_every_update = true;
    loop_config.sonic.enabled = options.observation_mode == hpom::ObservationMode::kSonic;
    loop_config.sonic.reference_mode = options.sonic_reference_mode;
    loop_config.sonic.reference_path = options.sonic_reference_path;
    loop_config.sonic.encoder_model_path = options.sonic_encoder_path;
    loop_config.sonic.require_encoder = !options.sonic_allow_zero_token;
    loop_config.sonic.prefer_coreml = options.sonic_encoder_force_cpu ? false : options.prefer_coreml;
    loop_config.sonic.force_cpu = options.force_cpu || options.sonic_encoder_force_cpu;
    loop_config.sonic.coreml_require_static_shapes = options.coreml_require_static_shapes;
    loop_config.sonic.coreml_enable_on_subgraphs = options.coreml_enable_on_subgraphs;
    loop_config.sonic.coreml_create_mlprogram = options.coreml_create_mlprogram;
    loop_config.sonic.coreml_use_model_cache = options.coreml_use_model_cache;
    loop_config.sonic.coreml_compute_units = options.coreml_compute_units;
    loop_config.sonic.coreml_cache_dir = options.coreml_cache_dir;
    loop_config.sonic.motion_rate_hz = options.sonic_motion_rate_hz;
    loop_config.sonic.reference_amplitude = options.sonic_reference_amplitude;
    loop_config.sonic.reference_frequency_hz = options.sonic_reference_frequency_hz;

    RuntimeShared shared;
    const auto stop_template = make_stop_command(options.robot_type, profile.joint_count);
    {
      std::lock_guard<std::mutex> lock(shared.mutex);
      shared.latest_command = stop_template;
      shared.latest_command_update_ns = hpom::monotonic_time_ns();
    }

    std::unique_ptr<hpom::PolicyLoop> policy =
        std::make_unique<hpom::PolicyLoop>(hpom::create_policy_engine(config), loop_config);
    const std::string backend_name = policy->backend_name();
    const std::size_t observation_size = policy->observation_size();
    const std::size_t action_size = policy->action_size();
    const double policy_rate_hz = policy->policy_rate_hz();

    std::cout << "hpom-live robot=" << hpom::robot_type_name(options.robot_type)
              << " joints=" << profile.joint_count
              << " profile=" << profile.name
              << " backend=" << backend_name
              << " action_mode=" << hpom::action_mode_name(options.action_mode)
              << " observation_mode=" << hpom::observation_mode_name(options.observation_mode)
              << " sonic_reference=" << hpom::sonic_reference_mode_name(options.sonic_reference_mode)
              << " policy_rate_hz=" << policy_rate_hz
              << " io_rate_hz=" << options.rate_hz
              << " obs_dim=" << observation_size
              << " act_dim=" << action_size
              << " motors=" << (options.enable_motors ? "enabled" : "disabled")
              << "\n";

    const uint64_t io_period_ns = static_cast<uint64_t>(1'000'000'000.0 / options.rate_hz);
    const uint64_t policy_period_ns =
        policy_rate_hz > 0.0 ? static_cast<uint64_t>(1'000'000'000.0 / policy_rate_hz) : 0ULL;
    const uint64_t policy_timeout_ns = static_cast<uint64_t>(options.policy_timeout_ms) * 1'000'000ULL;
    const uint64_t state_timeout_ns = static_cast<uint64_t>(options.state_timeout_ms) * 1'000'000ULL;

    std::thread io_thread([&]() {
      hpom::configure_current_thread_realtime("hpom-io", 85, nullptr);
      hpom::UdpSocket state_socket = hpom::UdpSocket::bind_any(options.state_port, false);
      state_socket.set_recv_timeout_ms(1);
      hpom::UdpSocket command_socket = hpom::UdpSocket::open();
      const hpom::UdpEndpoint bridge_command_endpoint(options.bridge_host, options.command_port);
      uint64_t command_seq = 0;
      uint64_t next_ns = hpom::monotonic_time_ns();

      while (g_running.load()) {
        const uint64_t loop_start_ns = hpom::monotonic_time_ns();
        hpom::WirePacket<hpom::RobotStatePayload> state_packet{};
        const ssize_t n = state_socket.recv(&state_packet, sizeof(state_packet));
        if (n >= 0) {
          if (static_cast<std::size_t>(n) == sizeof(state_packet) &&
              hpom::validate_packet(state_packet, hpom::FrameType::kRobotState)) {
            std::lock_guard<std::mutex> lock(shared.mutex);
            shared.latest_state = state_packet.payload;
            shared.latest_state_seq = state_packet.header.seq;
            shared.latest_state_receive_ns = hpom::monotonic_time_ns();
            shared.have_state = true;
            shared.states.fetch_add(1, std::memory_order_relaxed);
            shared.last_state_seq.store(state_packet.header.seq, std::memory_order_relaxed);
          } else {
            shared.invalid_states.fetch_add(1, std::memory_order_relaxed);
          }
        }

        hpom::PolicyCommandPayload command = stop_template;
        bool send_command = false;
        const uint64_t now_ns = hpom::monotonic_time_ns();
        {
          std::lock_guard<std::mutex> lock(shared.mutex);
          const bool fresh_policy =
              shared.have_command && (now_ns - shared.latest_command_update_ns <= policy_timeout_ns);
          const bool fresh_state =
              shared.have_state && (now_ns - shared.latest_state_receive_ns <= state_timeout_ns);
          if (fresh_policy && fresh_state) {
            command = shared.latest_command;
            command.ack_seq = shared.latest_state_seq;
            command.enable = options.enable_motors ? 1 : 0;
            command.estop = 0;
            send_command = true;
          }
        }

        if (send_command) {
          const auto command_packet = hpom::make_packet(hpom::FrameType::kPolicyCommand, ++command_seq,
                                                       hpom::monotonic_time_ns(), command);
          const ssize_t sent =
              command_socket.send_to(&command_packet, sizeof(command_packet), bridge_command_endpoint);
          if (sent == static_cast<ssize_t>(sizeof(command_packet))) {
            shared.commands_sent.fetch_add(1, std::memory_order_relaxed);
          }
        } else {
          shared.command_stale_skips.fetch_add(1, std::memory_order_relaxed);
        }

        const uint64_t elapsed_ns = hpom::monotonic_time_ns() - loop_start_ns;
        if (elapsed_ns > io_period_ns) {
          shared.deadline_misses.fetch_add(1, std::memory_order_relaxed);
        }
        shared.io_ticks.fetch_add(1, std::memory_order_relaxed);

        next_ns += io_period_ns;
        hpom::sleep_until_ns(next_ns);
      }

      const auto stop_packet = hpom::make_packet(hpom::FrameType::kPolicyCommand, ++command_seq,
                                                hpom::monotonic_time_ns(), stop_template);
      command_socket.send_to(&stop_packet, sizeof(stop_packet), bridge_command_endpoint);
    });

    std::thread policy_thread([&]() {
      hpom::configure_current_thread_realtime("hpom-policy", 80, nullptr);
      uint64_t next_ns = hpom::monotonic_time_ns();
      while (g_running.load()) {
        hpom::RobotStatePayload state{};
        uint64_t state_seq = 0;
        bool have_fresh_state = false;
        const uint64_t now_ns = hpom::monotonic_time_ns();
        {
          std::lock_guard<std::mutex> lock(shared.mutex);
          have_fresh_state =
              shared.have_state && (now_ns - shared.latest_state_receive_ns <= state_timeout_ns);
          if (have_fresh_state) {
            state = shared.latest_state;
            state_seq = shared.latest_state_seq;
          }
        }

        if (have_fresh_state) {
          hpom::PolicyCommandPayload command{};
          uint64_t inference_latency_ns = 0;
          bool ran_inference = false;
          if (policy->update(state, now_ns, &command, &inference_latency_ns, &ran_inference)) {
            command.ack_seq = state_seq;
            command.enable = options.enable_motors ? 1 : 0;
            command.estop = 0;
            {
              std::lock_guard<std::mutex> lock(shared.mutex);
              shared.latest_command = command;
              shared.latest_command_update_ns = hpom::monotonic_time_ns();
              shared.have_command = true;
            }
            if (ran_inference) {
              shared.policy_steps.fetch_add(1, std::memory_order_relaxed);
            }
            shared.last_inference_latency_ns.store(inference_latency_ns, std::memory_order_relaxed);
          } else {
            shared.policy_errors.fetch_add(1, std::memory_order_relaxed);
            std::lock_guard<std::mutex> lock(shared.mutex);
            shared.have_command = false;
            shared.latest_command = stop_template;
          }
        } else {
          shared.state_stale_skips.fetch_add(1, std::memory_order_relaxed);
        }

        if (policy_period_ns > 0ULL) {
          next_ns += policy_period_ns;
          hpom::sleep_until_ns(next_ns);
        } else {
          hpom::sleep_for_ns(1'000'000ULL);
        }
      }
    });

    uint64_t last_io_ticks = 0;
    uint64_t last_states = 0;
    uint64_t last_invalid_states = 0;
    uint64_t last_commands_sent = 0;
    uint64_t last_command_stale_skips = 0;
    uint64_t last_deadline_misses = 0;
    uint64_t last_policy_steps = 0;
    uint64_t last_policy_errors = 0;
    uint64_t last_state_stale_skips = 0;

    while (g_running.load()) {
      hpom::sleep_for_ns(1'000'000'000ULL);
      const uint64_t io_ticks = shared.io_ticks.load(std::memory_order_relaxed);
      const uint64_t states = shared.states.load(std::memory_order_relaxed);
      const uint64_t invalid_states = shared.invalid_states.load(std::memory_order_relaxed);
      const uint64_t commands_sent = shared.commands_sent.load(std::memory_order_relaxed);
      const uint64_t command_stale_skips = shared.command_stale_skips.load(std::memory_order_relaxed);
      const uint64_t deadline_misses = shared.deadline_misses.load(std::memory_order_relaxed);
      const uint64_t policy_steps = shared.policy_steps.load(std::memory_order_relaxed);
      const uint64_t policy_errors = shared.policy_errors.load(std::memory_order_relaxed);
      const uint64_t state_stale_skips = shared.state_stale_skips.load(std::memory_order_relaxed);

      std::cout << "io_ticks=" << (io_ticks - last_io_ticks)
                << " states=" << (states - last_states)
                << " commands=" << (commands_sent - last_commands_sent)
                << " stale_skips=" << (command_stale_skips - last_command_stale_skips)
                << " invalid_states=" << (invalid_states - last_invalid_states)
                << " io_deadline_misses=" << (deadline_misses - last_deadline_misses)
                << " policy_steps=" << (policy_steps - last_policy_steps)
                << " policy_errors=" << (policy_errors - last_policy_errors)
                << " state_stale_skips=" << (state_stale_skips - last_state_stale_skips)
                << " last_infer_us="
                << (shared.last_inference_latency_ns.load(std::memory_order_relaxed) / 1000)
                << " last_state_seq=" << shared.last_state_seq.load(std::memory_order_relaxed)
                << "\n";

      last_io_ticks = io_ticks;
      last_states = states;
      last_invalid_states = invalid_states;
      last_commands_sent = commands_sent;
      last_command_stale_skips = command_stale_skips;
      last_deadline_misses = deadline_misses;
      last_policy_steps = policy_steps;
      last_policy_errors = policy_errors;
      last_state_stale_skips = state_stale_skips;
    }

    if (policy_thread.joinable()) {
      policy_thread.join();
    }
    if (io_thread.joinable()) {
      io_thread.join();
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "hpom-live: " << e.what() << "\n";
    usage(argv[0]);
    return 1;
  }
}

#include "hpom/policy_runtime.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "hpom/realtime.hpp"

namespace hpom {

namespace {

float clamp_float(float value, float lo, float hi) {
  return std::max(lo, std::min(value, hi));
}

std::vector<float> joint_vector(const float values[kMaxJoints], std::size_t count) {
  return std::vector<float>(values, values + std::min<std::size_t>(count, kMaxJoints));
}

struct SonicReferenceFrame {
  std::vector<float> q;
  std::vector<float> dq;
  std::vector<float> smpl_joints;
  float root_z = 0.78F;
  std::array<float, 4> root_quat = {1.0F, 0.0F, 0.0F, 0.0F};
  std::array<float, 6> smpl_anchor = {1.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F};
  bool has_smpl_anchor = false;
};

bool starts_with_numeric_csv_value(const std::string& line) {
  const auto first = line.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return false;
  }
  const char c = line[first];
  return (c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.';
}

std::array<float, 4> normalize_quaternion(std::array<float, 4> q) {
  const float norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (norm <= 1e-6F) {
    return {1.0F, 0.0F, 0.0F, 0.0F};
  }
  for (float& v : q) {
    v /= norm;
  }
  return q;
}

std::array<float, 4> conjugate_quaternion(const std::array<float, 4>& q) {
  return {q[0], -q[1], -q[2], -q[3]};
}

std::array<float, 4> multiply_quaternion(const std::array<float, 4>& a,
                                         const std::array<float, 4>& b) {
  return {
      a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
      a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
      a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
      a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  };
}

std::array<float, 6> quaternion_to_rotation_6d(const std::array<float, 4>& q_in) {
  const auto q = normalize_quaternion(q_in);
  const float w = q[0];
  const float x = q[1];
  const float y = q[2];
  const float z = q[3];
  const float r00 = 1.0F - 2.0F * (y * y + z * z);
  const float r01 = 2.0F * (x * y - z * w);
  const float r10 = 2.0F * (x * y + z * w);
  const float r11 = 1.0F - 2.0F * (x * x + z * z);
  const float r20 = 2.0F * (x * z - y * w);
  const float r21 = 2.0F * (y * z + x * w);
  return {r00, r01, r10, r11, r20, r21};
}

std::array<float, 6> relative_anchor_6d(const std::array<float, 4>& base_quat_raw,
                                        const std::array<float, 4>& reference_root_quat_raw) {
  const auto base_quat = normalize_quaternion(base_quat_raw);
  const auto reference_root_quat = normalize_quaternion(reference_root_quat_raw);
  const auto base_to_reference =
      multiply_quaternion(conjugate_quaternion(base_quat), reference_root_quat);
  return quaternion_to_rotation_6d(base_to_reference);
}

std::filesystem::path sibling_reference_csv(const std::filesystem::path& reference_path,
                                            std::string_view filename) {
  return std::filesystem::is_directory(reference_path) ? reference_path / filename
                                                       : reference_path.parent_path() / filename;
}

std::filesystem::path first_existing_reference_csv(const std::filesystem::path& reference_path,
                                                   const std::vector<std::string>& filenames) {
  if (std::filesystem::is_regular_file(reference_path)) {
    return reference_path;
  }
  for (const auto& filename : filenames) {
    const std::filesystem::path candidate = reference_path / filename;
    if (std::filesystem::is_regular_file(candidate)) {
      return candidate;
    }
  }
  return reference_path / filenames.front();
}

std::vector<float> parse_reference_csv_row(const std::string& line, std::size_t expected_min_values,
                                           const std::string& path) {
  std::vector<float> values;
  std::stringstream stream(line);
  std::string cell;
  while (std::getline(stream, cell, ',')) {
    const auto first = cell.find_first_not_of(" \t\r\n");
    const auto last = cell.find_last_not_of(" \t\r\n");
    if (first == std::string::npos) {
      continue;
    }
    const std::string trimmed = cell.substr(first, last - first + 1);
    std::size_t parsed = 0;
    try {
      const float value = std::stof(trimmed, &parsed);
      if (parsed != trimmed.size()) {
        throw std::invalid_argument("trailing characters");
      }
      values.push_back(value);
    } catch (const std::exception&) {
      if (line.rfind("version https://git-lfs.github.com/spec", 0) == 0) {
        throw std::runtime_error("reference CSV appears to be a Git LFS pointer, not downloaded data: " + path);
      }
      throw std::runtime_error("failed to parse reference CSV value in " + path + ": " + trimmed);
    }
  }
  if (values.size() < expected_min_values) {
    throw std::runtime_error("reference CSV row has too few values in " + path + ": expected at least " +
                             std::to_string(expected_min_values) + ", got " + std::to_string(values.size()));
  }
  values.resize(expected_min_values);
  return values;
}

std::vector<std::vector<float>> read_reference_csv(const std::filesystem::path& path,
                                                   std::size_t expected_min_values) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("failed to open SONIC reference CSV: " + path.string());
  }

  std::vector<std::vector<float>> rows;
  std::string line;
  while (std::getline(file, line)) {
    if (line.find_first_not_of(" \t\r\n") == std::string::npos) {
      continue;
    }
    if (line.rfind("version https://git-lfs.github.com/spec", 0) == 0) {
      throw std::runtime_error("reference CSV appears to be a Git LFS pointer, not downloaded data: " +
                               path.string());
    }
    if (!starts_with_numeric_csv_value(line)) {
      continue;
    }
    rows.push_back(parse_reference_csv_row(line, expected_min_values, path.string()));
  }
  if (rows.empty()) {
    throw std::runtime_error("SONIC reference CSV is empty: " + path.string());
  }
  return rows;
}

class TermHistory {
 public:
  TermHistory(std::vector<float> scale, std::size_t history_length)
      : scale_(std::move(scale)), history_length_(std::max<std::size_t>(1, history_length)) {}

  void reset(const std::vector<float>& sample) {
    buffer_.clear();
    for (std::size_t i = 0; i < history_length_; ++i) {
      add(sample);
    }
  }

  void add(const std::vector<float>& sample) {
    std::vector<float> scaled = sample;
    const std::size_t count = std::min(scaled.size(), scale_.size());
    for (std::size_t i = 0; i < count; ++i) {
      scaled[i] *= scale_[i];
    }
    buffer_.push_back(std::move(scaled));
    while (buffer_.size() > history_length_) {
      buffer_.pop_front();
    }
  }

  void append_to(std::vector<float>* output) const {
    for (const auto& entry : buffer_) {
      output->insert(output->end(), entry.begin(), entry.end());
    }
  }

  std::size_t flattened_size() const { return scale_.size() * history_length_; }

 private:
  std::vector<float> scale_;
  std::size_t history_length_;
  std::deque<std::vector<float>> buffer_;
};

class SampleHistory {
 public:
  explicit SampleHistory(std::size_t history_length)
      : history_length_(std::max<std::size_t>(1, history_length)) {}

  void reset(const std::vector<float>& sample) {
    buffer_.clear();
    for (std::size_t i = 0; i < history_length_; ++i) {
      add(sample);
    }
  }

  void add(const std::vector<float>& sample) {
    buffer_.push_back(sample);
    while (buffer_.size() > history_length_) {
      buffer_.pop_front();
    }
  }

  void append_oldest_first(std::vector<float>* output) const {
    for (const auto& entry : buffer_) {
      output->insert(output->end(), entry.begin(), entry.end());
    }
  }

  std::size_t flattened_size(std::size_t sample_size) const { return sample_size * history_length_; }

 private:
  std::size_t history_length_;
  std::deque<std::vector<float>> buffer_;
};

}  // namespace

class PolicyLoop::Impl {
 public:
  Impl(PolicyEngine* engine, PolicyLoopConfig config)
      : engine_(engine),
        config_(std::move(config)),
        base_ang_vel_(config_.profile.base_ang_vel_scale, config_.profile.history_length),
        projected_gravity_(config_.profile.projected_gravity_scale, config_.profile.history_length),
        velocity_commands_(config_.profile.velocity_commands_scale, config_.profile.history_length),
        gait_phase_(config_.profile.gait_phase_scale, config_.profile.history_length),
        joint_pos_rel_(config_.profile.joint_pos_rel_scale, config_.profile.history_length),
        joint_vel_rel_(config_.profile.joint_vel_rel_scale, config_.profile.history_length),
        last_action_(config_.profile.last_action_scale, config_.profile.history_length),
        sonic_base_ang_vel_(kSonicHistoryLength),
        sonic_joint_pos_(kSonicHistoryLength),
        sonic_joint_vel_(kSonicHistoryLength),
        sonic_last_action_(kSonicHistoryLength),
        sonic_gravity_(kSonicHistoryLength),
        joints_(config_.profile.joint_count),
        policy_dt_ns_(config_.infer_every_update
                          ? 0ULL
                          : (config_.policy_dt > 0.0 ? static_cast<uint64_t>(config_.policy_dt * 1e9)
                                                      : 0ULL)) {
    if (engine_ == nullptr) {
      throw std::invalid_argument("policy engine is required");
    }
    if (joints_ == 0 || joints_ > kMaxJoints) {
      throw std::invalid_argument("policy loop joint count must be in 1..35");
    }

    cached_q_des_.assign(joints_, 0.0F);
    cached_dq_des_.assign(joints_, 0.0F);
    cached_kp_.assign(joints_, 0.0F);
    cached_kd_.assign(joints_, 0.0F);
    cached_tau_ff_.assign(joints_, 0.0F);
    last_raw_action_for_obs_.assign(joints_, 0.0F);

    if (config_.infer_every_update && config_.policy_dt <= 0.0 && config_.profile.policy_step_dt > 0.0) {
      config_.policy_dt = config_.profile.policy_step_dt;
    } else if (!config_.infer_every_update && policy_dt_ns_ == 0ULL && config_.profile.policy_step_dt > 0.0) {
      policy_dt_ns_ = static_cast<uint64_t>(config_.profile.policy_step_dt * 1e9);
      config_.policy_dt = config_.profile.policy_step_dt;
    }
    config_.sonic.enabled = config_.sonic.enabled || config_.observation_mode == ObservationMode::kSonic;
    if (config_.observation_mode == ObservationMode::kSonic) {
      initialize_sonic_reference();
      initialize_sonic_encoder();
    }
    validate_engine_contract();
    observation_buffer_.reserve(observation_size());
    raw_action_buffer_.reserve(action_size());
    sonic_encoder_observation_buffer_.reserve(kSonicEncoderInputSize);
    sonic_token_buffer_.assign(kSonicTokenSize, 0.0F);
  }

  std::size_t observation_size() const {
    if (config_.observation_mode == ObservationMode::kSonic) {
      return kSonicPolicyObservationSize;
    }
    return base_ang_vel_.flattened_size() + projected_gravity_.flattened_size() +
           velocity_commands_.flattened_size() + gait_phase_.flattened_size() +
           joint_pos_rel_.flattened_size() +
           joint_vel_rel_.flattened_size() + last_action_.flattened_size();
  }

  std::size_t action_size() const { return engine_->output_size(); }

  double policy_rate_hz() const { return config_.policy_dt > 0.0 ? (1.0 / config_.policy_dt) : 0.0; }

  const DeployProfile& profile() const { return config_.profile; }

  bool update(const RobotStatePayload& state, uint64_t now_ns, PolicyCommandPayload* command,
              uint64_t* inference_latency_ns, bool* ran_inference) {
    if (command == nullptr) {
      return false;
    }
    if (inference_latency_ns != nullptr) {
      *inference_latency_ns = 0;
    }
    if (ran_inference != nullptr) {
      *ran_inference = false;
    }

    if (!initialized_) {
      reset_histories(state);
      initialized_ = true;
    }

    const bool should_infer = !have_action_ || policy_dt_ns_ == 0ULL ||
                              (now_ns - last_inference_ns_ >= policy_dt_ns_);
    if (should_infer) {
      append_current_terms(state);
      const uint64_t infer_start_ns = monotonic_time_ns();
      build_observation(&observation_buffer_);

      if (!engine_->infer(observation_buffer_, &raw_action_buffer_)) {
        return false;
      }
      const uint64_t infer_end_ns = monotonic_time_ns();
      last_inference_ns_ = now_ns;
      if (inference_latency_ns != nullptr) {
        *inference_latency_ns = infer_end_ns - infer_start_ns;
      }
      if (ran_inference != nullptr) {
        *ran_inference = true;
      }
      process_action(state, raw_action_buffer_);
      std::fill(last_raw_action_for_obs_.begin(), last_raw_action_for_obs_.end(), 0.0F);
      const std::size_t action_count = std::min(joints_, raw_action_buffer_.size());
      std::copy_n(raw_action_buffer_.begin(), action_count, last_raw_action_for_obs_.begin());
      have_action_ = true;
      if (config_.observation_mode == ObservationMode::kSonic && config_.policy_dt > 0.0) {
        sonic_reference_time_s_ += static_cast<float>(config_.policy_dt);
      }
    }

    *command = PolicyCommandPayload{};
    command->robot_type = static_cast<uint8_t>(config_.profile.robot_type);
    command->joint_count = static_cast<uint8_t>(joints_);
    command->mode_pr = state.mode_pr;
    command->mode_machine = state.mode_machine;
    for (std::size_t i = 0; i < joints_; ++i) {
      command->q_des[i] = cached_q_des_[i];
      command->dq_des[i] = cached_dq_des_[i];
      command->kp[i] = cached_kp_[i];
      command->kd[i] = cached_kd_[i];
      command->tau_ff[i] = cached_tau_ff_[i];
    }
    return true;
  }

 private:
  void reset_histories(const RobotStatePayload& state) {
    current_state_quaternion_ = {state.quaternion[0], state.quaternion[1],
                                 state.quaternion[2], state.quaternion[3]};
    base_ang_vel_.reset({state.gyroscope[0], state.gyroscope[1], state.gyroscope[2]});
    const auto gravity = projected_gravity_from_quaternion(state.quaternion);
    projected_gravity_.reset({gravity[0], gravity[1], gravity[2]});
    velocity_commands_.reset({config_.motion_command.vx, config_.motion_command.vy, config_.motion_command.wz});
    if (!config_.profile.gait_phase_scale.empty()) {
      gait_phase_.reset(advance_gait_phase());
    }

    std::vector<float> q_rel = joint_vector(state.q, joints_);
    for (std::size_t i = 0; i < joints_ && i < config_.profile.default_joint_pos.size(); ++i) {
      q_rel[i] -= config_.profile.default_joint_pos[i];
    }
    joint_pos_rel_.reset(q_rel);
    joint_vel_rel_.reset(joint_vector(state.dq, joints_));
    last_action_.reset(last_raw_action_for_obs_);
    sonic_base_ang_vel_.reset({state.gyroscope[0], state.gyroscope[1], state.gyroscope[2]});
    sonic_joint_pos_.reset(q_rel);
    sonic_joint_vel_.reset(joint_vector(state.dq, joints_));
    sonic_last_action_.reset(last_raw_action_for_obs_);
    sonic_gravity_.reset({gravity[0], gravity[1], gravity[2]});
  }

  void append_current_terms(const RobotStatePayload& state) {
    current_state_quaternion_ = {state.quaternion[0], state.quaternion[1],
                                 state.quaternion[2], state.quaternion[3]};
    base_ang_vel_.add({state.gyroscope[0], state.gyroscope[1], state.gyroscope[2]});
    const auto gravity = projected_gravity_from_quaternion(state.quaternion);
    projected_gravity_.add({gravity[0], gravity[1], gravity[2]});
    velocity_commands_.add({config_.motion_command.vx, config_.motion_command.vy, config_.motion_command.wz});
    if (!config_.profile.gait_phase_scale.empty()) {
      gait_phase_.add(advance_gait_phase());
    }

    std::vector<float> q_rel = joint_vector(state.q, joints_);
    for (std::size_t i = 0; i < joints_ && i < config_.profile.default_joint_pos.size(); ++i) {
      q_rel[i] -= config_.profile.default_joint_pos[i];
    }
    joint_pos_rel_.add(q_rel);
    joint_vel_rel_.add(joint_vector(state.dq, joints_));
    last_action_.add(last_raw_action_for_obs_);
    sonic_base_ang_vel_.add({state.gyroscope[0], state.gyroscope[1], state.gyroscope[2]});
    sonic_joint_pos_.add(q_rel);
    sonic_joint_vel_.add(joint_vector(state.dq, joints_));
    sonic_last_action_.add(last_raw_action_for_obs_);
    sonic_gravity_.add({gravity[0], gravity[1], gravity[2]});
  }

  void build_observation(std::vector<float>* observation) {
    observation->clear();
    observation->reserve(observation_size());
    if (config_.observation_mode == ObservationMode::kSonic) {
      build_sonic_observation(observation);
      return;
    }
    base_ang_vel_.append_to(observation);
    projected_gravity_.append_to(observation);
    velocity_commands_.append_to(observation);
    gait_phase_.append_to(observation);
    joint_pos_rel_.append_to(observation);
    joint_vel_rel_.append_to(observation);
    last_action_.append_to(observation);
  }

  void initialize_sonic_encoder() {
    if (config_.sonic.encoder_model_path.empty()) {
      if (config_.sonic.require_encoder) {
        throw std::invalid_argument(
            "SONIC observation mode requires --sonic-encoder unless --sonic-allow-zero-token is set");
      }
      return;
    }
    PolicyEngineConfig encoder_config;
    encoder_config.model_path = config_.sonic.encoder_model_path;
    encoder_config.engine_name = "hpom-sonic-encoder";
    encoder_config.prefer_coreml = config_.sonic.prefer_coreml;
    encoder_config.force_cpu = config_.sonic.force_cpu;
    encoder_config.coreml_require_static_shapes = config_.sonic.coreml_require_static_shapes;
    encoder_config.coreml_enable_on_subgraphs = config_.sonic.coreml_enable_on_subgraphs;
    encoder_config.coreml_create_mlprogram = config_.sonic.coreml_create_mlprogram;
    encoder_config.coreml_use_model_cache = config_.sonic.coreml_use_model_cache;
    encoder_config.coreml_compute_units = config_.sonic.coreml_compute_units;
    encoder_config.coreml_cache_dir = config_.sonic.coreml_cache_dir;
    encoder_config.robot_type = config_.profile.robot_type;
    encoder_config.joint_count = config_.profile.joint_count;
    sonic_encoder_ = create_policy_engine(encoder_config);
    if (sonic_encoder_->input_size() != kSonicEncoderInputSize) {
      throw std::runtime_error("SONIC encoder input dimension mismatch: expected " +
                               std::to_string(kSonicEncoderInputSize) + ", got " +
                               std::to_string(sonic_encoder_->input_size()));
    }
    if (sonic_encoder_->output_size() != kSonicTokenSize) {
      throw std::runtime_error("SONIC encoder output dimension mismatch: expected " +
                               std::to_string(kSonicTokenSize) + ", got " +
                               std::to_string(sonic_encoder_->output_size()));
    }
  }

  void initialize_sonic_reference() {
    if (config_.sonic.reference_path.empty()) {
      return;
    }
    const std::filesystem::path reference_path(config_.sonic.reference_path);
    if (config_.sonic.reference_mode == SonicReferenceMode::kG1) {
      initialize_sonic_g1_reference(reference_path);
      return;
    }
    if (config_.sonic.reference_mode == SonicReferenceMode::kSmpl) {
      initialize_sonic_smpl_reference(reference_path);
      return;
    }
    if (config_.sonic.reference_mode == SonicReferenceMode::kTeleop) {
      throw std::invalid_argument(
          "--sonic-reference is not used by teleop mode; use the live teleop interface or omit --sonic-reference");
    }
  }

  void initialize_sonic_g1_reference(const std::filesystem::path& reference_path) {
    const std::filesystem::path joint_pos_path =
        std::filesystem::is_directory(reference_path) ? reference_path / "joint_pos.csv" : reference_path;
    const std::filesystem::path joint_vel_path = sibling_reference_csv(reference_path, "joint_vel.csv");
    const std::filesystem::path body_pos_path = sibling_reference_csv(reference_path, "body_pos.csv");
    const std::filesystem::path body_quat_path = sibling_reference_csv(reference_path, "body_quat.csv");

    const auto joint_pos_rows = read_reference_csv(joint_pos_path, joints_);
    std::vector<std::vector<float>> joint_vel_rows;
    if (std::filesystem::is_regular_file(joint_vel_path)) {
      joint_vel_rows = read_reference_csv(joint_vel_path, joints_);
    }
    std::vector<std::vector<float>> body_pos_rows;
    if (std::filesystem::is_regular_file(body_pos_path)) {
      body_pos_rows = read_reference_csv(body_pos_path, 3);
    }
    std::vector<std::vector<float>> body_quat_rows;
    if (std::filesystem::is_regular_file(body_quat_path)) {
      body_quat_rows = read_reference_csv(body_quat_path, 4);
    }

    sonic_reference_frames_.clear();
    sonic_reference_frames_.reserve(joint_pos_rows.size());
    for (std::size_t frame = 0; frame < joint_pos_rows.size(); ++frame) {
      SonicReferenceFrame reference_frame;
      reference_frame.q = joint_pos_rows[frame];
      if (!joint_vel_rows.empty()) {
        reference_frame.dq = joint_vel_rows[std::min(frame, joint_vel_rows.size() - 1)];
      } else {
        reference_frame.dq.assign(joints_, 0.0F);
      }
      if (!body_pos_rows.empty()) {
        reference_frame.root_z = body_pos_rows[std::min(frame, body_pos_rows.size() - 1)][2];
      }
      if (!body_quat_rows.empty()) {
        const auto& quat = body_quat_rows[std::min(frame, body_quat_rows.size() - 1)];
        reference_frame.root_quat = {quat[0], quat[1], quat[2], quat[3]};
      }
      sonic_reference_frames_.push_back(std::move(reference_frame));
    }
  }

  void initialize_sonic_smpl_reference(const std::filesystem::path& reference_path) {
    constexpr std::size_t kSmplJointDim = 72;
    const std::filesystem::path smpl_joints_path =
        first_existing_reference_csv(reference_path, {"smpl_joints.csv", "smpl_joint.csv"});
    const std::filesystem::path smpl_anchor_path = sibling_reference_csv(reference_path, "smpl_anchor.csv");
    const std::filesystem::path joint_pos_path = sibling_reference_csv(reference_path, "joint_pos.csv");
    const std::filesystem::path joint_vel_path = sibling_reference_csv(reference_path, "joint_vel.csv");
    const std::filesystem::path body_quat_path =
        first_existing_reference_csv(reference_path, {"body_quat.csv", "smpl_root_quat.csv"});

    const auto smpl_joints_rows = read_reference_csv(smpl_joints_path, kSmplJointDim);
    std::vector<std::vector<float>> smpl_anchor_rows;
    if (std::filesystem::is_regular_file(smpl_anchor_path)) {
      smpl_anchor_rows = read_reference_csv(smpl_anchor_path, 6);
    }
    std::vector<std::vector<float>> joint_pos_rows;
    if (std::filesystem::is_regular_file(joint_pos_path)) {
      joint_pos_rows = read_reference_csv(joint_pos_path, joints_);
    }
    std::vector<std::vector<float>> joint_vel_rows;
    if (std::filesystem::is_regular_file(joint_vel_path)) {
      joint_vel_rows = read_reference_csv(joint_vel_path, joints_);
    }
    std::vector<std::vector<float>> body_quat_rows;
    if (std::filesystem::is_regular_file(body_quat_path)) {
      body_quat_rows = read_reference_csv(body_quat_path, 4);
    }

    sonic_reference_frames_.clear();
    sonic_reference_frames_.reserve(smpl_joints_rows.size());
    for (std::size_t frame = 0; frame < smpl_joints_rows.size(); ++frame) {
      SonicReferenceFrame reference_frame;
      reference_frame.smpl_joints = smpl_joints_rows[frame];
      if (!joint_pos_rows.empty()) {
        reference_frame.q = joint_pos_rows[std::min(frame, joint_pos_rows.size() - 1)];
      } else {
        reference_frame.q = config_.profile.default_joint_pos;
        if (reference_frame.q.size() < joints_) {
          reference_frame.q.resize(joints_, 0.0F);
        }
      }
      if (!joint_vel_rows.empty()) {
        reference_frame.dq = joint_vel_rows[std::min(frame, joint_vel_rows.size() - 1)];
      } else {
        reference_frame.dq.assign(joints_, 0.0F);
      }
      if (!body_quat_rows.empty()) {
        const auto& quat = body_quat_rows[std::min(frame, body_quat_rows.size() - 1)];
        reference_frame.root_quat = {quat[0], quat[1], quat[2], quat[3]};
      }
      if (!smpl_anchor_rows.empty()) {
        const auto& anchor = smpl_anchor_rows[std::min(frame, smpl_anchor_rows.size() - 1)];
        reference_frame.smpl_anchor = {anchor[0], anchor[1], anchor[2], anchor[3], anchor[4], anchor[5]};
        reference_frame.has_smpl_anchor = true;
      }
      sonic_reference_frames_.push_back(std::move(reference_frame));
    }
  }

  void validate_engine_contract() const {
    const std::size_t expected_observation = observation_size();
    if (engine_->input_size() != 0 && engine_->input_size() != expected_observation) {
      throw std::runtime_error("policy input dimension mismatch: expected " +
                               std::to_string(expected_observation) + ", got " +
                               std::to_string(engine_->input_size()));
    }

    const std::size_t expected_action =
        config_.action_mode == ActionMode::kFullCommand ? joints_ * 5U : joints_;
    if (engine_->output_size() < expected_action) {
      throw std::runtime_error("policy output dimension mismatch: expected at least " +
                               std::to_string(expected_action) + ", got " +
                               std::to_string(engine_->output_size()));
    }
  }

  void build_sonic_observation(std::vector<float>* observation) {
    std::fill(sonic_token_buffer_.begin(), sonic_token_buffer_.end(), 0.0F);
    if (sonic_encoder_ != nullptr) {
      build_sonic_encoder_observation(&sonic_encoder_observation_buffer_);
      if (!sonic_encoder_->infer(sonic_encoder_observation_buffer_, &sonic_token_buffer_)) {
        throw std::runtime_error("SONIC encoder inference failed");
      }
      if (sonic_token_buffer_.size() < kSonicTokenSize) {
        sonic_token_buffer_.resize(kSonicTokenSize, 0.0F);
      }
    }

    observation->insert(observation->end(), sonic_token_buffer_.begin(),
                        sonic_token_buffer_.begin() + kSonicTokenSize);
    sonic_base_ang_vel_.append_oldest_first(observation);
    sonic_joint_pos_.append_oldest_first(observation);
    sonic_joint_vel_.append_oldest_first(observation);
    sonic_last_action_.append_oldest_first(observation);
    sonic_gravity_.append_oldest_first(observation);
    if (observation->size() != kSonicPolicyObservationSize) {
      throw std::runtime_error("internal SONIC policy observation dimension mismatch");
    }
  }

  void build_sonic_encoder_observation(std::vector<float>* observation) {
    observation->assign(kSonicEncoderInputSize, 0.0F);
    observation->at(0) = static_cast<float>(sonic_mode_id());
    switch (config_.sonic.reference_mode) {
      case SonicReferenceMode::kG1:
        fill_sonic_g1_reference(observation);
        break;
      case SonicReferenceMode::kTeleop:
        fill_sonic_teleop_reference(observation);
        break;
      case SonicReferenceMode::kSmpl:
        fill_sonic_smpl_reference(observation);
        break;
    }
  }

  int sonic_mode_id() const {
    switch (config_.sonic.reference_mode) {
      case SonicReferenceMode::kG1:
        return 0;
      case SonicReferenceMode::kTeleop:
        return 1;
      case SonicReferenceMode::kSmpl:
        return 2;
    }
    return 0;
  }

  std::vector<float> sonic_reference_pose(float time_s) const {
    if (!sonic_reference_frames_.empty()) {
      return sonic_reference_frame(time_s).q;
    }
    std::vector<float> q = config_.profile.default_joint_pos;
    if (q.size() < joints_) {
      q.resize(joints_, 0.0F);
    }
    const float amp = config_.sonic.reference_amplitude;
    const float phase = 2.0F * static_cast<float>(M_PI) * config_.sonic.reference_frequency_hz * time_s;
    if (amp != 0.0F && q.size() >= 12) {
      q[0] += amp * std::sin(phase);
      q[3] += amp * 0.5F * std::sin(phase);
      q[6] += amp * std::sin(phase + static_cast<float>(M_PI));
      q[9] += amp * 0.5F * std::sin(phase + static_cast<float>(M_PI));
    }
    return q;
  }

  std::vector<float> sonic_reference_velocity(float time_s) const {
    if (!sonic_reference_frames_.empty()) {
      return sonic_reference_frame(time_s).dq;
    }
    std::vector<float> dq(joints_, 0.0F);
    const float amp = config_.sonic.reference_amplitude;
    const float omega = 2.0F * static_cast<float>(M_PI) * config_.sonic.reference_frequency_hz;
    const float phase = omega * time_s;
    if (amp != 0.0F && dq.size() >= 12) {
      dq[0] = amp * omega * std::cos(phase);
      dq[3] = amp * 0.5F * omega * std::cos(phase);
      dq[6] = amp * omega * std::cos(phase + static_cast<float>(M_PI));
      dq[9] = amp * 0.5F * omega * std::cos(phase + static_cast<float>(M_PI));
    }
    return dq;
  }

  const SonicReferenceFrame& sonic_reference_frame(float time_s) const {
    if (sonic_reference_frames_.empty()) {
      throw std::runtime_error("SONIC reference frame requested without loaded reference data");
    }
    const float safe_rate_hz = std::max(1.0F, config_.sonic.motion_rate_hz);
    const auto frame_index =
        static_cast<std::size_t>(std::max(0.0F, time_s) * safe_rate_hz) % sonic_reference_frames_.size();
    return sonic_reference_frames_[frame_index];
  }

  SonicReferenceFrame synthetic_sonic_reference_frame(float time_s) const {
    SonicReferenceFrame frame;
    frame.q = config_.profile.default_joint_pos;
    if (frame.q.size() < joints_) {
      frame.q.resize(joints_, 0.0F);
    }
    frame.dq.assign(joints_, 0.0F);
    const float amp = config_.sonic.reference_amplitude;
    const float omega = 2.0F * static_cast<float>(M_PI) * config_.sonic.reference_frequency_hz;
    const float phase = omega * time_s;
    if (amp != 0.0F && frame.q.size() >= 12) {
      frame.q[0] += amp * std::sin(phase);
      frame.q[3] += amp * 0.5F * std::sin(phase);
      frame.q[6] += amp * std::sin(phase + static_cast<float>(M_PI));
      frame.q[9] += amp * 0.5F * std::sin(phase + static_cast<float>(M_PI));
      frame.dq[0] = amp * omega * std::cos(phase);
      frame.dq[3] = amp * 0.5F * omega * std::cos(phase);
      frame.dq[6] = amp * omega * std::cos(phase + static_cast<float>(M_PI));
      frame.dq[9] = amp * 0.5F * omega * std::cos(phase + static_cast<float>(M_PI));
    }
    frame.root_quat = current_state_quaternion_;
    return frame;
  }

  SonicReferenceFrame sonic_reference_frame_or_default(float time_s) const {
    if (!sonic_reference_frames_.empty()) {
      return sonic_reference_frame(time_s);
    }
    return synthetic_sonic_reference_frame(time_s);
  }

  std::array<float, 6> identity_anchor_6d() const {
    return {1.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F};
  }

  void fill_sonic_g1_reference(std::vector<float>* observation) {
    constexpr std::size_t kModeDim = 4;
    constexpr std::size_t kJointPosOffset = kModeDim;
    constexpr std::size_t kJointVelOffset = kJointPosOffset + 290;
    constexpr std::size_t kRootZ10Offset = kJointVelOffset + 290;
    constexpr std::size_t kRootZOffset = kRootZ10Offset + 10;
    constexpr std::size_t kAnchorOffset = kRootZOffset + 1;
    constexpr std::size_t kAnchor10Offset = kAnchorOffset + 6;
    observation->at(0) = 0.0F;
    for (std::size_t frame = 0; frame < kSonicHistoryLength; ++frame) {
      const float time_s = static_cast<float>(frame) * 5.0F /
                           std::max(1.0F, config_.sonic.motion_rate_hz) + sonic_reference_time_s_;
      const auto synthetic_reference =
          sonic_reference_frames_.empty() ? synthetic_sonic_reference_frame(time_s) : SonicReferenceFrame{};
      const auto& reference =
          sonic_reference_frames_.empty() ? synthetic_reference : sonic_reference_frame(time_s);
      std::copy_n(reference.q.begin(), joints_, observation->begin() + static_cast<std::ptrdiff_t>(kJointPosOffset + frame * joints_));
      std::copy_n(reference.dq.begin(), joints_, observation->begin() + static_cast<std::ptrdiff_t>(kJointVelOffset + frame * joints_));
      const auto anchor = relative_anchor_6d(current_state_quaternion_, reference.root_quat);
      std::copy(anchor.begin(), anchor.end(),
                observation->begin() + static_cast<std::ptrdiff_t>(kAnchor10Offset + frame * anchor.size()));
    }
  }

  void fill_sonic_teleop_reference(std::vector<float>* observation) {
    constexpr std::size_t kAnchorOffset = 595;
    constexpr std::size_t kLowerPosOffset = 661;
    constexpr std::size_t kLowerVelOffset = kLowerPosOffset + 120;
    constexpr std::size_t kVrTargetOffset = kLowerVelOffset + 120;
    constexpr std::size_t kVrOrientationOffset = kVrTargetOffset + 9;
    observation->at(0) = 1.0F;
    const std::array<int, 12> lower = {0, 3, 6, 9, 13, 17, 1, 4, 7, 10, 14, 18};
    for (std::size_t frame = 0; frame < kSonicHistoryLength; ++frame) {
      const float time_s = static_cast<float>(frame) * 5.0F /
                           std::max(1.0F, config_.sonic.motion_rate_hz) + sonic_reference_time_s_;
      const auto synthetic_reference =
          sonic_reference_frames_.empty() ? synthetic_sonic_reference_frame(time_s) : SonicReferenceFrame{};
      const auto& reference =
          sonic_reference_frames_.empty() ? synthetic_reference : sonic_reference_frame(time_s);
      for (std::size_t i = 0; i < lower.size(); ++i) {
        observation->at(kLowerPosOffset + frame * lower.size() + i) =
            reference.q[static_cast<std::size_t>(lower[i])];
        observation->at(kLowerVelOffset + frame * lower.size() + i) =
            reference.dq[static_cast<std::size_t>(lower[i])];
      }
    }
    const std::array<float, 9> vr_pos = {0.25F, 0.18F, 0.35F, 0.25F, -0.18F, 0.35F, 0.0F, 0.0F, 0.45F};
    const std::array<float, 12> vr_orn = {1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F,
                                          1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F};
    std::copy(vr_pos.begin(), vr_pos.end(), observation->begin() + static_cast<std::ptrdiff_t>(kVrTargetOffset));
    std::copy(vr_orn.begin(), vr_orn.end(), observation->begin() + static_cast<std::ptrdiff_t>(kVrOrientationOffset));
    const auto anchor = identity_anchor_6d();
    std::copy(anchor.begin(), anchor.end(), observation->begin() + static_cast<std::ptrdiff_t>(kAnchorOffset));
  }

  void fill_sonic_smpl_reference(std::vector<float>* observation) {
    constexpr std::size_t kSmplOffset = 922;
    constexpr std::size_t kSmplJointDim = 72;
    constexpr std::size_t kSmplAnchorOffset = kSmplOffset + 720;
    constexpr std::size_t kWristOffset = kSmplAnchorOffset + 60;
    observation->at(0) = 2.0F;
    for (std::size_t frame = 0; frame < kSonicHistoryLength; ++frame) {
      const float time_s = static_cast<float>(frame) * 5.0F /
                           std::max(1.0F, config_.sonic.motion_rate_hz) + sonic_reference_time_s_;
      const auto synthetic_reference =
          sonic_reference_frames_.empty() ? synthetic_sonic_reference_frame(time_s) : SonicReferenceFrame{};
      const auto& reference =
          sonic_reference_frames_.empty() ? synthetic_reference : sonic_reference_frame(time_s);
      if (reference.smpl_joints.size() >= kSmplJointDim) {
        std::copy_n(reference.smpl_joints.begin(), kSmplJointDim,
                    observation->begin() + static_cast<std::ptrdiff_t>(kSmplOffset + frame * kSmplJointDim));
      }
      const auto anchor = reference.smpl_joints.empty()
                              ? identity_anchor_6d()
                              : (reference.has_smpl_anchor
                                     ? reference.smpl_anchor
                                     : relative_anchor_6d(current_state_quaternion_, reference.root_quat));
      std::copy(anchor.begin(), anchor.end(),
                observation->begin() + static_cast<std::ptrdiff_t>(kSmplAnchorOffset + frame * anchor.size()));
      const auto& q = reference.q;
      const std::array<int, 6> wrists = {19, 20, 21, 26, 27, 28};
      for (std::size_t i = 0; i < wrists.size(); ++i) {
        observation->at(kWristOffset + frame * wrists.size() + i) = q[static_cast<std::size_t>(wrists[i])];
      }
    }
  }

  std::vector<float> advance_gait_phase() {
    if (config_.profile.gait_phase_scale.empty() || config_.profile.gait_phase_period <= 0.0 ||
        config_.policy_dt <= 0.0) {
      return {};
    }
    global_phase_ += static_cast<float>(config_.policy_dt / config_.profile.gait_phase_period);
    global_phase_ = std::fmod(global_phase_, 1.0F);
    if (global_phase_ < 0.0F) {
      global_phase_ += 1.0F;
    }
    const float angle = global_phase_ * 2.0F * static_cast<float>(M_PI);
    return {std::sin(angle), std::cos(angle)};
  }

  void process_action(const RobotStatePayload& state, const std::vector<float>& raw_action) {
    if (config_.action_mode == ActionMode::kFullCommand && raw_action.size() >= joints_ * 5U) {
      for (std::size_t i = 0; i < joints_; ++i) {
        cached_q_des_[i] = raw_action[i] * config_.action_scale;
        cached_dq_des_[i] = raw_action[joints_ + i] * config_.action_scale;
        cached_kp_[i] = std::max(0.0F, raw_action[joints_ * 2U + i]);
        cached_kd_[i] = std::max(0.0F, raw_action[joints_ * 3U + i]);
        cached_tau_ff_[i] = raw_action[joints_ * 4U + i] * config_.action_scale;
      }
    } else {
      for (std::size_t i = 0; i < joints_; ++i) {
        const float raw = i < raw_action.size() ? raw_action[i] : 0.0F;
        const float per_joint_scale = i < config_.profile.action_scale.size() ? config_.profile.action_scale[i] : 1.0F;
        const float per_joint_offset = i < config_.profile.action_offset.size() ? config_.profile.action_offset[i] : 0.0F;
        const float scaled = raw * per_joint_scale * config_.action_scale;

        cached_q_des_[i] =
            config_.action_mode == ActionMode::kDeltaPosition ? state.q[i] + scaled : per_joint_offset + scaled;
        cached_dq_des_[i] = 0.0F;
        cached_kp_[i] = config_.default_kp >= 0.0F
                            ? config_.default_kp
                            : (i < config_.profile.stiffness.size() ? config_.profile.stiffness[i] : 40.0F);
        cached_kd_[i] = config_.default_kd >= 0.0F
                            ? config_.default_kd
                            : (i < config_.profile.damping.size() ? config_.profile.damping[i] : 1.0F);
        cached_tau_ff_[i] = 0.0F;
      }
    }

    for (std::size_t i = 0; i < joints_; ++i) {
      if (config_.max_position_step > 0.0F) {
        const float lo = std::max(-config_.max_abs_q, state.q[i] - config_.max_position_step);
        const float hi = std::min(config_.max_abs_q, state.q[i] + config_.max_position_step);
        cached_q_des_[i] = clamp_float(cached_q_des_[i], lo, hi);
      } else {
        cached_q_des_[i] = clamp_float(cached_q_des_[i], -config_.max_abs_q, config_.max_abs_q);
      }
    }
  }

  PolicyEngine* engine_;
  PolicyLoopConfig config_;
  static constexpr std::size_t kSonicHistoryLength = 10;
  static constexpr std::size_t kSonicTokenSize = 64;
  static constexpr std::size_t kSonicPolicyObservationSize = 994;
  static constexpr std::size_t kSonicEncoderInputSize = 1762;
  TermHistory base_ang_vel_;
  TermHistory projected_gravity_;
  TermHistory velocity_commands_;
  TermHistory gait_phase_;
  TermHistory joint_pos_rel_;
  TermHistory joint_vel_rel_;
  TermHistory last_action_;
  SampleHistory sonic_base_ang_vel_;
  SampleHistory sonic_joint_pos_;
  SampleHistory sonic_joint_vel_;
  SampleHistory sonic_last_action_;
  SampleHistory sonic_gravity_;
  std::size_t joints_;
  uint64_t policy_dt_ns_;
  uint64_t last_inference_ns_ = 0;
  bool initialized_ = false;
  bool have_action_ = false;
  float global_phase_ = 0.0F;
  float sonic_reference_time_s_ = 0.0F;
  std::array<float, 4> current_state_quaternion_ = {1.0F, 0.0F, 0.0F, 0.0F};

  std::vector<float> cached_q_des_;
  std::vector<float> cached_dq_des_;
  std::vector<float> cached_kp_;
  std::vector<float> cached_kd_;
  std::vector<float> cached_tau_ff_;
  std::vector<float> last_raw_action_for_obs_;
  std::vector<float> observation_buffer_;
  std::vector<float> raw_action_buffer_;
  std::vector<float> sonic_encoder_observation_buffer_;
  std::vector<float> sonic_token_buffer_;
  std::unique_ptr<PolicyEngine> sonic_encoder_;
  std::vector<SonicReferenceFrame> sonic_reference_frames_;
};

PolicyLoop::PolicyLoop(std::unique_ptr<PolicyEngine> engine, PolicyLoopConfig config)
    : engine_(std::move(engine)), impl_(std::make_unique<Impl>(engine_.get(), std::move(config))) {}

PolicyLoop::~PolicyLoop() = default;

const char* PolicyLoop::backend_name() const { return engine_->backend_name(); }

const DeployProfile& PolicyLoop::profile() const { return impl_->profile(); }

std::size_t PolicyLoop::observation_size() const { return impl_->observation_size(); }

std::size_t PolicyLoop::action_size() const { return impl_->action_size(); }

double PolicyLoop::policy_rate_hz() const { return impl_->policy_rate_hz(); }

bool PolicyLoop::update(const RobotStatePayload& state, uint64_t now_ns, PolicyCommandPayload* command,
                        uint64_t* inference_latency_ns, bool* ran_inference) {
  return impl_->update(state, now_ns, command, inference_latency_ns, ran_inference);
}

ObservationMode parse_observation_mode(const std::string& value) {
  if (value == "deploy" || value == "default") return ObservationMode::kDeploy;
  if (value == "sonic" || value == "gear-sonic" || value == "gear_sonic") return ObservationMode::kSonic;
  throw std::invalid_argument("unknown observation mode: " + value);
}

const char* observation_mode_name(ObservationMode mode) {
  switch (mode) {
    case ObservationMode::kDeploy:
      return "deploy";
    case ObservationMode::kSonic:
      return "sonic";
  }
  return "unknown";
}

SonicReferenceMode parse_sonic_reference_mode(const std::string& value) {
  if (value == "g1" || value == "g1-tracking" || value == "robot") return SonicReferenceMode::kG1;
  if (value == "teleop" || value == "vr") return SonicReferenceMode::kTeleop;
  if (value == "smpl" || value == "human") return SonicReferenceMode::kSmpl;
  throw std::invalid_argument("unknown SONIC reference mode: " + value);
}

const char* sonic_reference_mode_name(SonicReferenceMode mode) {
  switch (mode) {
    case SonicReferenceMode::kG1:
      return "g1";
    case SonicReferenceMode::kTeleop:
      return "teleop";
    case SonicReferenceMode::kSmpl:
      return "smpl";
  }
  return "unknown";
}

}  // namespace hpom

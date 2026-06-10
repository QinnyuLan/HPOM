#include "hpom/policy_runtime.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <stdexcept>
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

std::vector<float> extract_last_action_observation(const std::vector<float>& action, std::size_t joint_count) {
  std::vector<float> observation(joint_count, 0.0F);
  const std::size_t count = std::min(joint_count, action.size());
  std::copy_n(action.begin(), count, observation.begin());
  return observation;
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
        joints_(config_.profile.joint_count),
        policy_dt_ns_(config_.policy_dt > 0.0 ? static_cast<uint64_t>(config_.policy_dt * 1e9) : 0ULL) {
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

    if (policy_dt_ns_ == 0ULL && config_.profile.policy_step_dt > 0.0) {
      policy_dt_ns_ = static_cast<uint64_t>(config_.profile.policy_step_dt * 1e9);
      config_.policy_dt = config_.profile.policy_step_dt;
    }
  }

  std::size_t observation_size() const {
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
      std::vector<float> observation;
      observation.reserve(observation_size());
      base_ang_vel_.append_to(&observation);
      projected_gravity_.append_to(&observation);
      velocity_commands_.append_to(&observation);
      gait_phase_.append_to(&observation);
      joint_pos_rel_.append_to(&observation);
      joint_vel_rel_.append_to(&observation);
      last_action_.append_to(&observation);

      std::vector<float> raw_action;
      const uint64_t infer_start_ns = monotonic_time_ns();
      if (!engine_->infer(observation, &raw_action)) {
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
      process_action(state, raw_action);
      last_raw_action_for_obs_ = extract_last_action_observation(raw_action, joints_);
      have_action_ = true;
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
  }

  void append_current_terms(const RobotStatePayload& state) {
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
      const float lo = std::max(-config_.max_abs_q, state.q[i] - config_.max_position_step);
      const float hi = std::min(config_.max_abs_q, state.q[i] + config_.max_position_step);
      cached_q_des_[i] = clamp_float(cached_q_des_[i], lo, hi);
    }
  }

  PolicyEngine* engine_;
  PolicyLoopConfig config_;
  TermHistory base_ang_vel_;
  TermHistory projected_gravity_;
  TermHistory velocity_commands_;
  TermHistory gait_phase_;
  TermHistory joint_pos_rel_;
  TermHistory joint_vel_rel_;
  TermHistory last_action_;
  std::size_t joints_;
  uint64_t policy_dt_ns_;
  uint64_t last_inference_ns_ = 0;
  bool initialized_ = false;
  bool have_action_ = false;
  float global_phase_ = 0.0F;

  std::vector<float> cached_q_des_;
  std::vector<float> cached_dq_des_;
  std::vector<float> cached_kp_;
  std::vector<float> cached_kd_;
  std::vector<float> cached_tau_ff_;
  std::vector<float> last_raw_action_for_obs_;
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

}  // namespace hpom

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "hpom/deploy_profile.hpp"
#include "hpom/policy_engine.hpp"

namespace hpom {

struct VelocityCommand {
  float vx = 0.0F;
  float vy = 0.0F;
  float wz = 0.0F;
};

struct PolicyLoopConfig {
  DeployProfile profile;
  ActionMode action_mode = ActionMode::kPosition;
  float action_scale = 1.0F;
  float default_kp = -1.0F;
  float default_kd = -1.0F;
  float max_abs_q = 6.28F;
  float max_position_step = 0.35F;
  double policy_dt = 0.0;
  VelocityCommand motion_command;
};

class PolicyLoop {
 public:
  PolicyLoop(std::unique_ptr<PolicyEngine> engine, PolicyLoopConfig config);
  ~PolicyLoop();

  const char* backend_name() const;
  const DeployProfile& profile() const;
  std::size_t observation_size() const;
  std::size_t action_size() const;
  double policy_rate_hz() const;

  bool update(const RobotStatePayload& state, uint64_t now_ns, PolicyCommandPayload* command,
              uint64_t* inference_latency_ns, bool* ran_inference);

 private:
  class Impl;

  std::unique_ptr<PolicyEngine> engine_;
  std::unique_ptr<Impl> impl_;
};

}  // namespace hpom

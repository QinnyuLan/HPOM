#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "hpom/deploy_profile.hpp"
#include "hpom/policy_engine.hpp"

namespace hpom {

struct VelocityCommand {
  float vx = 0.0F;
  float vy = 0.0F;
  float wz = 0.0F;
};

enum class ObservationMode {
  kDeploy,
  kSonic,
};

enum class SonicReferenceMode {
  kG1,
  kTeleop,
  kSmpl,
};

struct SonicRuntimeConfig {
  bool enabled = false;
  SonicReferenceMode reference_mode = SonicReferenceMode::kG1;
  std::string reference_path;
  std::string encoder_model_path;
  bool require_encoder = true;
  bool prefer_coreml = true;
  bool force_cpu = false;
  bool coreml_require_static_shapes = true;
  bool coreml_enable_on_subgraphs = false;
  bool coreml_create_mlprogram = false;
  bool coreml_use_model_cache = false;
  std::string coreml_compute_units;
  std::string coreml_cache_dir;
  float motion_rate_hz = 50.0F;
  float reference_amplitude = 0.0F;
  float reference_frequency_hz = 0.5F;
};

struct PolicyLoopConfig {
  DeployProfile profile;
  ObservationMode observation_mode = ObservationMode::kDeploy;
  ActionMode action_mode = ActionMode::kPosition;
  float action_scale = 1.0F;
  float default_kp = -1.0F;
  float default_kd = -1.0F;
  float max_abs_q = 6.28F;
  float max_position_step = 0.0F;
  double policy_dt = 0.0;
  bool infer_every_update = false;
  VelocityCommand motion_command;
  SonicRuntimeConfig sonic;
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

ObservationMode parse_observation_mode(const std::string& value);
const char* observation_mode_name(ObservationMode mode);
SonicReferenceMode parse_sonic_reference_mode(const std::string& value);
const char* sonic_reference_mode_name(SonicReferenceMode mode);

}  // namespace hpom

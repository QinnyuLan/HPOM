#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hpom/wire_protocol.hpp"

namespace hpom {

enum class ActionMode {
  kPosition,
  kDeltaPosition,
  kFullCommand,
};

struct PolicyEngineConfig {
  std::string model_path;
  bool prefer_coreml = true;
  bool force_cpu = false;
  RobotType robot_type = RobotType::kG1;
  std::size_t joint_count = 29;
};

class PolicyEngine {
 public:
  virtual ~PolicyEngine() = default;
  virtual bool available() const = 0;
  virtual const char* backend_name() const = 0;
  virtual std::size_t input_size() const = 0;
  virtual std::size_t output_size() const = 0;
  virtual bool infer(const std::vector<float>& observation, std::vector<float>* action) = 0;
};

std::unique_ptr<PolicyEngine> create_policy_engine(const PolicyEngineConfig& config);
ActionMode parse_action_mode(const std::string& value);
const char* action_mode_name(ActionMode mode);

}  // namespace hpom

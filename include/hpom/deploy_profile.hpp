#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "hpom/wire_protocol.hpp"

namespace hpom {

struct DeployProfile {
  std::string name;
  RobotType robot_type = RobotType::kUnknown;
  std::size_t joint_count = 0;
  double policy_step_dt = 0.0;

  // policy index -> native low-level index
  std::vector<int> joint_ids_map;
  // native low-level index -> policy index
  std::vector<int> inverse_joint_ids_map;

  std::vector<float> default_joint_pos;
  std::vector<float> stiffness;
  std::vector<float> damping;

  std::vector<float> action_scale;
  std::vector<float> action_offset;

  std::vector<float> base_ang_vel_scale;
  std::vector<float> projected_gravity_scale;
  std::vector<float> velocity_commands_scale;
  std::vector<float> gait_phase_scale;
  double gait_phase_period = 0.0;
  std::vector<float> joint_pos_rel_scale;
  std::vector<float> joint_vel_rel_scale;
  std::vector<float> last_action_scale;

  std::size_t history_length = 1;
};

std::vector<int> g1_isaaclab_to_mujoco_map();
std::vector<int> g1_mujoco_to_isaaclab_map();

DeployProfile load_deploy_profile(std::string_view name, RobotType robot_type, std::size_t joint_count);
const char* default_deploy_profile_name(RobotType robot_type, std::size_t joint_count);
std::array<float, 3> projected_gravity_from_quaternion(const float quaternion[4]);

}  // namespace hpom

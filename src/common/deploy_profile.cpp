#include "hpom/deploy_profile.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>

namespace hpom {

namespace {

std::vector<int> make_identity_map(std::size_t count) {
  std::vector<int> map(count);
  for (std::size_t i = 0; i < count; ++i) {
    map[i] = static_cast<int>(i);
  }
  return map;
}

std::vector<int> make_inverse_map(const std::vector<int>& map, std::size_t count) {
  std::vector<int> inverse(count, -1);
  for (std::size_t policy_index = 0; policy_index < map.size(); ++policy_index) {
    const int native_index = map[policy_index];
    if (native_index < 0 || static_cast<std::size_t>(native_index) >= count) {
      throw std::invalid_argument("joint_ids_map contains an out-of-range native index");
    }
    if (inverse[static_cast<std::size_t>(native_index)] >= 0) {
      throw std::invalid_argument("joint_ids_map contains duplicate native indices");
    }
    inverse[static_cast<std::size_t>(native_index)] = static_cast<int>(policy_index);
  }
  return inverse;
}

std::vector<float> filled(std::size_t count, float value) {
  return std::vector<float>(count, value);
}

std::vector<float> remap_native_to_policy(const std::vector<float>& native_values,
                                          const std::vector<int>& policy_to_native) {
  std::vector<float> policy_values(policy_to_native.size(), 0.0F);
  for (std::size_t policy_index = 0; policy_index < policy_to_native.size(); ++policy_index) {
    const int native_index = policy_to_native[policy_index];
    if (native_index < 0 || static_cast<std::size_t>(native_index) >= native_values.size()) {
      throw std::invalid_argument("native-to-policy remap contains an out-of-range index");
    }
    policy_values[policy_index] = native_values[static_cast<std::size_t>(native_index)];
  }
  return policy_values;
}

std::vector<int> g1_isaaclab_to_mujoco_map_impl() {
  return {
      0, 3, 6, 9, 13, 17, 1, 4, 7, 10, 14, 18, 2, 5, 8,
      11, 15, 19, 21, 23, 25, 27, 12, 16, 20, 22, 24, 26, 28,
  };
}

std::vector<int> g1_mujoco_to_isaaclab_map_impl() {
  return {
      0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
      16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
  };
}

DeployProfile make_identity_profile(RobotType robot_type, std::size_t joint_count) {
  DeployProfile profile;
  profile.name = "identity";
  profile.robot_type = robot_type;
  profile.joint_count = joint_count;
  profile.policy_step_dt = 0.0;
  profile.joint_ids_map = make_identity_map(joint_count);
  profile.inverse_joint_ids_map = make_identity_map(joint_count);
  profile.default_joint_pos = filled(joint_count, 0.0F);
  profile.stiffness = filled(joint_count, 40.0F);
  profile.damping = filled(joint_count, 1.0F);
  profile.action_scale = filled(joint_count, 1.0F);
  profile.action_offset = filled(joint_count, 0.0F);
  profile.base_ang_vel_scale = {1.0F, 1.0F, 1.0F};
  profile.projected_gravity_scale = {1.0F, 1.0F, 1.0F};
  profile.velocity_commands_scale = {1.0F, 1.0F, 1.0F};
  profile.gait_phase_scale = {};
  profile.gait_phase_period = 0.0;
  profile.joint_pos_rel_scale = filled(joint_count, 1.0F);
  profile.joint_vel_rel_scale = filled(joint_count, 1.0F);
  profile.last_action_scale = filled(joint_count, 1.0F);
  profile.history_length = 1;
  return profile;
}

DeployProfile make_unitree_rl_g1_velocity_profile() {
  DeployProfile profile;
  profile.name = "unitree_rl_g1_29dof_velocity_v0";
  profile.robot_type = RobotType::kG1;
  profile.joint_count = 29;
  profile.policy_step_dt = 0.02;
  profile.joint_ids_map = {
      0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
      16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
  };
  profile.inverse_joint_ids_map = make_inverse_map(profile.joint_ids_map, profile.joint_count);
  profile.default_joint_pos = {
      -0.1F, -0.1F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.3F,
      0.3F, 0.3F, 0.3F, -0.2F, -0.2F, 0.25F, -0.25F, 0.0F, 0.0F, 0.0F,
      0.0F, 0.97F, 0.97F, 0.15F, -0.15F, 0.0F, 0.0F, 0.0F, 0.0F,
  };
  profile.stiffness = {
      100.0F, 100.0F, 100.0F, 150.0F, 40.0F, 40.0F, 100.0F, 100.0F, 100.0F, 150.0F,
      40.0F, 40.0F, 200.0F, 200.0F, 200.0F, 40.0F, 40.0F, 40.0F, 40.0F, 40.0F,
      40.0F, 40.0F, 40.0F, 40.0F, 40.0F, 40.0F, 40.0F, 40.0F, 40.0F,
  };
  profile.damping = {
      2.0F, 2.0F, 2.0F, 4.0F, 2.0F, 2.0F, 2.0F, 2.0F, 2.0F, 4.0F,
      2.0F, 2.0F, 5.0F, 5.0F, 5.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F,
      10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F, 10.0F,
  };
  profile.action_scale = filled(profile.joint_count, 0.25F);
  profile.action_offset = profile.default_joint_pos;
  profile.base_ang_vel_scale = {0.2F, 0.2F, 0.2F};
  profile.projected_gravity_scale = {1.0F, 1.0F, 1.0F};
  profile.velocity_commands_scale = {1.0F, 1.0F, 1.0F};
  profile.gait_phase_scale = {};
  profile.gait_phase_period = 0.0;
  profile.joint_pos_rel_scale = filled(profile.joint_count, 1.0F);
  profile.joint_vel_rel_scale = filled(profile.joint_count, 0.05F);
  profile.last_action_scale = filled(profile.joint_count, 1.0F);
  profile.history_length = 5;
  return profile;
}

DeployProfile make_unitree_mjlab_g1_velocity_profile() {
  DeployProfile profile;
  profile.name = "unitree_mjlab_g1_velocity_v0";
  profile.robot_type = RobotType::kG1;
  profile.joint_count = 29;
  profile.policy_step_dt = 0.02;
  profile.joint_ids_map = make_identity_map(profile.joint_count);
  profile.inverse_joint_ids_map = make_identity_map(profile.joint_count);
  profile.stiffness = {
      40.2F, 99.1F, 40.2F, 99.1F, 28.5F, 28.5F, 40.2F, 99.1F, 40.2F, 99.1F,
      28.5F, 28.5F, 40.2F, 28.5F, 28.5F, 14.3F, 14.3F, 14.3F, 14.3F, 14.3F,
      16.8F, 16.8F, 14.3F, 14.3F, 14.3F, 14.3F, 14.3F, 16.8F, 16.8F,
  };
  profile.damping = {
      2.6F, 6.3F, 2.6F, 6.3F, 1.8F, 1.8F, 2.6F, 6.3F, 2.6F, 6.3F,
      1.8F, 1.8F, 2.6F, 1.8F, 1.8F, 0.9F, 0.9F, 0.9F, 0.9F, 0.9F,
      1.1F, 1.1F, 0.9F, 0.9F, 0.9F, 0.9F, 0.9F, 1.1F, 1.1F,
  };
  profile.default_joint_pos = {
      -0.1F, 0.0F, 0.0F, 0.3F, -0.2F, 0.0F,
      -0.1F, 0.0F, 0.0F, 0.3F, -0.2F, 0.0F,
      0.0F, 0.0F, 0.0F,
      0.35F, 0.18F, 0.0F, 0.87F, 0.0F, 0.0F, 0.0F,
      0.35F, -0.18F, 0.0F, 0.87F, 0.0F, 0.0F, 0.0F,
  };
  profile.action_scale = {
      0.55F, 0.35F, 0.55F, 0.35F, 0.44F, 0.44F, 0.55F, 0.35F, 0.55F, 0.35F,
      0.44F, 0.44F, 0.55F, 0.44F, 0.44F, 0.44F, 0.44F, 0.44F, 0.44F, 0.44F,
      0.07F, 0.07F, 0.44F, 0.44F, 0.44F, 0.44F, 0.44F, 0.07F, 0.07F,
  };
  profile.action_offset = profile.default_joint_pos;
  profile.base_ang_vel_scale = {1.0F, 1.0F, 1.0F};
  profile.projected_gravity_scale = {1.0F, 1.0F, 1.0F};
  profile.velocity_commands_scale = {1.0F, 1.0F, 1.0F};
  profile.gait_phase_scale = {1.0F, 1.0F};
  profile.gait_phase_period = 0.6;
  profile.joint_pos_rel_scale = filled(profile.joint_count, 1.0F);
  profile.joint_vel_rel_scale = filled(profile.joint_count, 1.0F);
  profile.last_action_scale = filled(profile.joint_count, 1.0F);
  profile.history_length = 1;
  return profile;
}

DeployProfile make_sonic_g1_release_profile() {
  constexpr float kPi = 3.1415926535F;
  constexpr float kNaturalFreq = 10.0F * 2.0F * kPi;
  constexpr float kDampingRatio = 2.0F;
  constexpr float kArmature5020 = 0.003609725F;
  constexpr float kArmature7520_14 = 0.010177520F;
  constexpr float kArmature7520_22 = 0.025101925F;
  constexpr float kArmature4010 = 0.00425F;
  constexpr float kStiffness5020 = kArmature5020 * kNaturalFreq * kNaturalFreq;
  constexpr float kStiffness7520_14 = kArmature7520_14 * kNaturalFreq * kNaturalFreq;
  constexpr float kStiffness7520_22 = kArmature7520_22 * kNaturalFreq * kNaturalFreq;
  constexpr float kStiffness4010 = kArmature4010 * kNaturalFreq * kNaturalFreq;
  constexpr float kDamping5020 = 2.0F * kDampingRatio * kArmature5020 * kNaturalFreq;
  constexpr float kDamping7520_14 = 2.0F * kDampingRatio * kArmature7520_14 * kNaturalFreq;
  constexpr float kDamping7520_22 = 2.0F * kDampingRatio * kArmature7520_22 * kNaturalFreq;
  constexpr float kDamping4010 = 2.0F * kDampingRatio * kArmature4010 * kNaturalFreq;
  constexpr float kEffort5020 = 25.0F;
  constexpr float kEffort7520_14 = 88.0F;
  constexpr float kEffort7520_22 = 139.0F;
  constexpr float kEffort4010 = 5.0F;

  DeployProfile profile;
  profile.name = "sonic_g1_release_v0";
  profile.robot_type = RobotType::kG1;
  profile.joint_count = 29;
  profile.policy_step_dt = 0.02;
  profile.joint_ids_map = g1_mujoco_to_isaaclab_map_impl();
  profile.inverse_joint_ids_map = make_inverse_map(profile.joint_ids_map, profile.joint_count);
  const std::vector<float> native_default_joint_pos = {
      -0.312F, 0.0F, 0.0F, 0.669F, -0.363F, 0.0F,
      -0.312F, 0.0F, 0.0F, 0.669F, -0.363F, 0.0F,
      0.0F, 0.0F, 0.0F,
      0.2F, 0.2F, 0.0F, 0.6F, 0.0F, 0.0F, 0.0F,
      0.2F, -0.2F, 0.0F, 0.6F, 0.0F, 0.0F, 0.0F,
  };
  const std::vector<float> native_stiffness = {
      kStiffness7520_22, kStiffness7520_22, kStiffness7520_14, kStiffness7520_22,
      2.0F * kStiffness5020, 2.0F * kStiffness5020,
      kStiffness7520_22, kStiffness7520_22, kStiffness7520_14, kStiffness7520_22,
      2.0F * kStiffness5020, 2.0F * kStiffness5020,
      kStiffness7520_14, 2.0F * kStiffness5020, 2.0F * kStiffness5020,
      kStiffness5020, kStiffness5020, kStiffness5020, kStiffness5020, kStiffness5020,
      kStiffness4010, kStiffness4010,
      kStiffness5020, kStiffness5020, kStiffness5020, kStiffness5020, kStiffness5020,
      kStiffness4010, kStiffness4010,
  };
  const std::vector<float> native_damping = {
      kDamping7520_22, kDamping7520_22, kDamping7520_14, kDamping7520_22,
      2.0F * kDamping5020, 2.0F * kDamping5020,
      kDamping7520_22, kDamping7520_22, kDamping7520_14, kDamping7520_22,
      2.0F * kDamping5020, 2.0F * kDamping5020,
      kDamping7520_14, 2.0F * kDamping5020, 2.0F * kDamping5020,
      kDamping5020, kDamping5020, kDamping5020, kDamping5020, kDamping5020,
      kDamping4010, kDamping4010,
      kDamping5020, kDamping5020, kDamping5020, kDamping5020, kDamping5020,
      kDamping4010, kDamping4010,
  };
  const std::vector<float> native_action_scale = {
      0.25F * kEffort7520_22 / kStiffness7520_22,
      0.25F * kEffort7520_22 / kStiffness7520_22,
      0.25F * kEffort7520_14 / kStiffness7520_14,
      0.25F * kEffort7520_22 / kStiffness7520_22,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort7520_22 / kStiffness7520_22,
      0.25F * kEffort7520_22 / kStiffness7520_22,
      0.25F * kEffort7520_14 / kStiffness7520_14,
      0.25F * kEffort7520_22 / kStiffness7520_22,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort7520_14 / kStiffness7520_14,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort4010 / kStiffness4010,
      0.25F * kEffort4010 / kStiffness4010,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort5020 / kStiffness5020,
      0.25F * kEffort4010 / kStiffness4010,
      0.25F * kEffort4010 / kStiffness4010,
  };
  profile.default_joint_pos = remap_native_to_policy(native_default_joint_pos, profile.joint_ids_map);
  profile.stiffness = remap_native_to_policy(native_stiffness, profile.joint_ids_map);
  profile.damping = remap_native_to_policy(native_damping, profile.joint_ids_map);
  profile.action_scale = remap_native_to_policy(native_action_scale, profile.joint_ids_map);
  profile.action_offset = profile.default_joint_pos;
  profile.base_ang_vel_scale = {1.0F, 1.0F, 1.0F};
  profile.projected_gravity_scale = {1.0F, 1.0F, 1.0F};
  profile.velocity_commands_scale = {};
  profile.gait_phase_scale = {};
  profile.gait_phase_period = 0.0;
  profile.joint_pos_rel_scale = filled(profile.joint_count, 1.0F);
  profile.joint_vel_rel_scale = filled(profile.joint_count, 1.0F);
  profile.last_action_scale = filled(profile.joint_count, 1.0F);
  profile.history_length = 10;
  return profile;
}

bool matches_alias(std::string_view name, std::string_view canonical) {
  return name == canonical || name == "auto" || name.empty();
}

std::array<float, 3> rotate_vector_by_quaternion(float w, float x, float y, float z,
                                                 const std::array<float, 3>& vector) {
  const float dot_uv = x * vector[0] + y * vector[1] + z * vector[2];
  const float dot_uu = x * x + y * y + z * z;
  const std::array<float, 3> cross = {
      y * vector[2] - z * vector[1],
      z * vector[0] - x * vector[2],
      x * vector[1] - y * vector[0],
  };
  return {
      2.0F * dot_uv * x + (w * w - dot_uu) * vector[0] + 2.0F * w * cross[0],
      2.0F * dot_uv * y + (w * w - dot_uu) * vector[1] + 2.0F * w * cross[1],
      2.0F * dot_uv * z + (w * w - dot_uu) * vector[2] + 2.0F * w * cross[2],
  };
}

}  // namespace

std::vector<int> g1_isaaclab_to_mujoco_map() { return g1_isaaclab_to_mujoco_map_impl(); }

std::vector<int> g1_mujoco_to_isaaclab_map() { return g1_mujoco_to_isaaclab_map_impl(); }

const char* default_deploy_profile_name(RobotType robot_type, std::size_t joint_count) {
  if (robot_type == RobotType::kG1 && joint_count == 29) {
    return "unitree_rl_g1_29dof_velocity_v0";
  }
  return "identity";
}

DeployProfile load_deploy_profile(std::string_view name, RobotType robot_type, std::size_t joint_count) {
  std::string canonical = name.empty() || name == "auto"
                              ? default_deploy_profile_name(robot_type, joint_count)
                              : std::string(name);

  if (canonical == "identity") {
    return make_identity_profile(robot_type, joint_count);
  }
  if (canonical == "unitree_rl_g1_29dof_velocity_v0" ||
      canonical == "unitree-rl-g1-29dof-velocity-v0" ||
      canonical == "g1_29dof_velocity_v0" ||
      canonical == "g1-29dof-velocity-v0") {
    if (robot_type != RobotType::kG1 || joint_count != 29) {
      throw std::invalid_argument("unitree_rl_g1_29dof_velocity_v0 requires robot g1 with 29 joints");
    }
    return make_unitree_rl_g1_velocity_profile();
  }
  if (canonical == "unitree_mjlab_g1_velocity_v0" ||
      canonical == "unitree-mjlab-g1-velocity-v0" ||
      canonical == "mjlab_g1_velocity_v0" ||
      canonical == "mjlab-g1-velocity-v0") {
    if (robot_type != RobotType::kG1 || joint_count != 29) {
      throw std::invalid_argument("unitree_mjlab_g1_velocity_v0 requires robot g1 with 29 joints");
    }
    return make_unitree_mjlab_g1_velocity_profile();
  }
  if (canonical == "sonic_g1_release_v0" ||
      canonical == "sonic-g1-release-v0" ||
      canonical == "gear_sonic_g1_release_v0" ||
      canonical == "gear-sonic-g1-release-v0") {
    if (robot_type != RobotType::kG1 || joint_count != 29) {
      throw std::invalid_argument("sonic_g1_release_v0 requires robot g1 with 29 joints");
    }
    return make_sonic_g1_release_profile();
  }
  throw std::invalid_argument("unknown deploy profile: " + std::string(name));
}

std::array<float, 3> projected_gravity_from_quaternion(const float quaternion[4]) {
  const std::array<float, 3> gravity_world = {0.0F, 0.0F, -1.0F};
  // Match Unitree RL Lab: q.conjugate() * gravity_world.
  return rotate_vector_by_quaternion(quaternion[0], -quaternion[1], -quaternion[2], -quaternion[3],
                                     gravity_world);
}

}  // namespace hpom

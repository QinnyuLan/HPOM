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
  throw std::invalid_argument("unknown deploy profile: " + std::string(name));
}

std::array<float, 3> projected_gravity_from_quaternion(const float quaternion[4]) {
  const std::array<float, 3> gravity_world = {0.0F, 0.0F, -1.0F};
  // Match Unitree RL Lab: q.conjugate() * gravity_world.
  return rotate_vector_by_quaternion(quaternion[0], -quaternion[1], -quaternion[2], -quaternion[3],
                                     gravity_world);
}

}  // namespace hpom

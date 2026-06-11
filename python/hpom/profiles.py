"""Deploy profile helpers shared by simulation tools."""

from __future__ import annotations

from dataclasses import dataclass

from hpom import wire


@dataclass(frozen=True, slots=True)
class DeployProfile:
    name: str
    robot_type: int
    joint_count: int
    policy_step_dt: float
    joint_ids_map: tuple[int, ...]
    inverse_joint_ids_map: tuple[int, ...]
    default_joint_pos: tuple[float, ...]
    stiffness: tuple[float, ...]
    damping: tuple[float, ...]
    action_scale: tuple[float, ...]
    action_offset: tuple[float, ...]
    history_length: int


def _identity_profile(robot_type: int, joint_count: int) -> DeployProfile:
    mapping = tuple(range(joint_count))
    return DeployProfile(
        name="identity",
        robot_type=robot_type,
        joint_count=joint_count,
        policy_step_dt=0.0,
        joint_ids_map=mapping,
        inverse_joint_ids_map=mapping,
        default_joint_pos=tuple(0.0 for _ in range(joint_count)),
        stiffness=tuple(40.0 for _ in range(joint_count)),
        damping=tuple(1.0 for _ in range(joint_count)),
        action_scale=tuple(1.0 for _ in range(joint_count)),
        action_offset=tuple(0.0 for _ in range(joint_count)),
        history_length=1,
    )


def _g1_velocity_profile() -> DeployProfile:
    mapping = (
        0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
        16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
    )
    inverse = [0] * len(mapping)
    for policy_idx, native_idx in enumerate(mapping):
        inverse[native_idx] = policy_idx
    default_joint_pos = (
        -0.1, -0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.3,
        0.3, 0.3, 0.3, -0.2, -0.2, 0.25, -0.25, 0.0, 0.0, 0.0,
        0.0, 0.97, 0.97, 0.15, -0.15, 0.0, 0.0, 0.0, 0.0,
    )
    stiffness = (
        100.0, 100.0, 100.0, 150.0, 40.0, 40.0, 100.0, 100.0, 100.0, 150.0,
        40.0, 40.0, 200.0, 200.0, 200.0, 40.0, 40.0, 40.0, 40.0, 40.0,
        40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0,
    )
    damping = (
        2.0, 2.0, 2.0, 4.0, 2.0, 2.0, 2.0, 2.0, 2.0, 4.0,
        2.0, 2.0, 5.0, 5.0, 5.0, 10.0, 10.0, 10.0, 10.0, 10.0,
        10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0,
    )
    action_scale = tuple(0.25 for _ in range(len(mapping)))
    return DeployProfile(
        name="unitree_rl_g1_29dof_velocity_v0",
        robot_type=wire.ROBOT_G1,
        joint_count=len(mapping),
        policy_step_dt=0.02,
        joint_ids_map=mapping,
        inverse_joint_ids_map=tuple(inverse),
        default_joint_pos=default_joint_pos,
        stiffness=stiffness,
        damping=damping,
        action_scale=action_scale,
        action_offset=default_joint_pos,
        history_length=5,
    )


def _mjlab_g1_velocity_profile() -> DeployProfile:
    mapping = tuple(range(29))
    default_joint_pos = (
        -0.1, 0.0, 0.0, 0.3, -0.2, 0.0,
        -0.1, 0.0, 0.0, 0.3, -0.2, 0.0,
        0.0, 0.0, 0.0,
        0.35, 0.18, 0.0, 0.87, 0.0, 0.0, 0.0,
        0.35, -0.18, 0.0, 0.87, 0.0, 0.0, 0.0,
    )
    stiffness = (
        40.2, 99.1, 40.2, 99.1, 28.5, 28.5, 40.2, 99.1, 40.2, 99.1,
        28.5, 28.5, 40.2, 28.5, 28.5, 14.3, 14.3, 14.3, 14.3, 14.3,
        16.8, 16.8, 14.3, 14.3, 14.3, 14.3, 14.3, 16.8, 16.8,
    )
    damping = (
        2.6, 6.3, 2.6, 6.3, 1.8, 1.8, 2.6, 6.3, 2.6, 6.3,
        1.8, 1.8, 2.6, 1.8, 1.8, 0.9, 0.9, 0.9, 0.9, 0.9,
        1.1, 1.1, 0.9, 0.9, 0.9, 0.9, 0.9, 1.1, 1.1,
    )
    action_scale = (
        0.55, 0.35, 0.55, 0.35, 0.44, 0.44, 0.55, 0.35, 0.55, 0.35,
        0.44, 0.44, 0.55, 0.44, 0.44, 0.44, 0.44, 0.44, 0.44, 0.44,
        0.07, 0.07, 0.44, 0.44, 0.44, 0.44, 0.44, 0.07, 0.07,
    )
    return DeployProfile(
        name="unitree_mjlab_g1_velocity_v0",
        robot_type=wire.ROBOT_G1,
        joint_count=29,
        policy_step_dt=0.02,
        joint_ids_map=mapping,
        inverse_joint_ids_map=mapping,
        default_joint_pos=default_joint_pos,
        stiffness=stiffness,
        damping=damping,
        action_scale=action_scale,
        action_offset=default_joint_pos,
        history_length=1,
    )


def _sonic_g1_release_profile() -> DeployProfile:
    pi = 3.1415926535
    natural_freq = 10.0 * 2.0 * pi
    damping_ratio = 2.0
    armature_5020 = 0.003609725
    armature_7520_14 = 0.010177520
    armature_7520_22 = 0.025101925
    armature_4010 = 0.00425
    stiffness_5020 = armature_5020 * natural_freq * natural_freq
    stiffness_7520_14 = armature_7520_14 * natural_freq * natural_freq
    stiffness_7520_22 = armature_7520_22 * natural_freq * natural_freq
    stiffness_4010 = armature_4010 * natural_freq * natural_freq
    damping_5020 = 2.0 * damping_ratio * armature_5020 * natural_freq
    damping_7520_14 = 2.0 * damping_ratio * armature_7520_14 * natural_freq
    damping_7520_22 = 2.0 * damping_ratio * armature_7520_22 * natural_freq
    damping_4010 = 2.0 * damping_ratio * armature_4010 * natural_freq
    effort_5020 = 25.0
    effort_7520_14 = 88.0
    effort_7520_22 = 139.0
    effort_4010 = 5.0
    mapping = (
        0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
        16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
    )
    inverse = [0] * len(mapping)
    for policy_idx, native_idx in enumerate(mapping):
        inverse[native_idx] = policy_idx
    native_default_joint_pos = (
        -0.312, 0.0, 0.0, 0.669, -0.363, 0.0,
        -0.312, 0.0, 0.0, 0.669, -0.363, 0.0,
        0.0, 0.0, 0.0,
        0.2, 0.2, 0.0, 0.6, 0.0, 0.0, 0.0,
        0.2, -0.2, 0.0, 0.6, 0.0, 0.0, 0.0,
    )
    native_stiffness = (
        stiffness_7520_22, stiffness_7520_22, stiffness_7520_14, stiffness_7520_22,
        2.0 * stiffness_5020, 2.0 * stiffness_5020,
        stiffness_7520_22, stiffness_7520_22, stiffness_7520_14, stiffness_7520_22,
        2.0 * stiffness_5020, 2.0 * stiffness_5020,
        stiffness_7520_14, 2.0 * stiffness_5020, 2.0 * stiffness_5020,
        stiffness_5020, stiffness_5020, stiffness_5020, stiffness_5020, stiffness_5020,
        stiffness_4010, stiffness_4010,
        stiffness_5020, stiffness_5020, stiffness_5020, stiffness_5020, stiffness_5020,
        stiffness_4010, stiffness_4010,
    )
    native_damping = (
        damping_7520_22, damping_7520_22, damping_7520_14, damping_7520_22,
        2.0 * damping_5020, 2.0 * damping_5020,
        damping_7520_22, damping_7520_22, damping_7520_14, damping_7520_22,
        2.0 * damping_5020, 2.0 * damping_5020,
        damping_7520_14, 2.0 * damping_5020, 2.0 * damping_5020,
        damping_5020, damping_5020, damping_5020, damping_5020, damping_5020,
        damping_4010, damping_4010,
        damping_5020, damping_5020, damping_5020, damping_5020, damping_5020,
        damping_4010, damping_4010,
    )
    native_action_scale = (
        0.25 * effort_7520_22 / stiffness_7520_22,
        0.25 * effort_7520_22 / stiffness_7520_22,
        0.25 * effort_7520_14 / stiffness_7520_14,
        0.25 * effort_7520_22 / stiffness_7520_22,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_7520_22 / stiffness_7520_22,
        0.25 * effort_7520_22 / stiffness_7520_22,
        0.25 * effort_7520_14 / stiffness_7520_14,
        0.25 * effort_7520_22 / stiffness_7520_22,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_7520_14 / stiffness_7520_14,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_4010 / stiffness_4010,
        0.25 * effort_4010 / stiffness_4010,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_5020 / stiffness_5020,
        0.25 * effort_4010 / stiffness_4010,
        0.25 * effort_4010 / stiffness_4010,
    )
    default_joint_pos = tuple(native_default_joint_pos[i] for i in mapping)
    stiffness = tuple(native_stiffness[i] for i in mapping)
    damping = tuple(native_damping[i] for i in mapping)
    action_scale = tuple(native_action_scale[i] for i in mapping)
    return DeployProfile(
        name="sonic_g1_release_v0",
        robot_type=wire.ROBOT_G1,
        joint_count=29,
        policy_step_dt=0.02,
        joint_ids_map=mapping,
        inverse_joint_ids_map=tuple(inverse),
        default_joint_pos=default_joint_pos,
        stiffness=stiffness,
        damping=damping,
        action_scale=action_scale,
        action_offset=default_joint_pos,
        history_length=10,
    )


def default_profile_name(robot_type: int, joint_count: int) -> str:
    if robot_type == wire.ROBOT_G1 and joint_count == 29:
        return "unitree_rl_g1_29dof_velocity_v0"
    return "identity"


def load_profile(name: str, robot_type: int, joint_count: int) -> DeployProfile:
    canonical = default_profile_name(robot_type, joint_count) if name in ("", "auto") else name
    if canonical == "identity":
        return _identity_profile(robot_type, joint_count)
    if canonical in {
        "unitree_rl_g1_29dof_velocity_v0",
        "unitree-rl-g1-29dof-velocity-v0",
        "g1_29dof_velocity_v0",
        "g1-29dof-velocity-v0",
    }:
        if robot_type != wire.ROBOT_G1 or joint_count != 29:
            raise ValueError("unitree_rl_g1_29dof_velocity_v0 requires robot g1 with 29 joints")
        return _g1_velocity_profile()
    if canonical in {
        "unitree_mjlab_g1_velocity_v0",
        "unitree-mjlab-g1-velocity-v0",
        "mjlab_g1_velocity_v0",
        "mjlab-g1-velocity-v0",
    }:
        if robot_type != wire.ROBOT_G1 or joint_count != 29:
            raise ValueError("unitree_mjlab_g1_velocity_v0 requires robot g1 with 29 joints")
        return _mjlab_g1_velocity_profile()
    if canonical in {
        "sonic_g1_release_v0",
        "sonic-g1-release-v0",
        "gear_sonic_g1_release_v0",
        "gear-sonic-g1-release-v0",
    }:
        if robot_type != wire.ROBOT_G1 or joint_count != 29:
            raise ValueError("sonic_g1_release_v0 requires robot g1 with 29 joints")
        return _sonic_g1_release_profile()
    raise ValueError(f"unknown deploy profile: {name}")

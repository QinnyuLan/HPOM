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
    raise ValueError(f"unknown deploy profile: {name}")

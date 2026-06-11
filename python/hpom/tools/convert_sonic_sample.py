"""Convert GEAR-SONIC Hugging Face sample_data PKLs to HPOM CSV references."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
from typing import Any

import joblib
import numpy as np


G1_MUJOCO_TO_ISAACLAB_DOF = (
    0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
    16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, help="Input sample_data .pkl")
    parser.add_argument("--output-dir", required=True, help="Output reference root")
    parser.add_argument("--kind", choices=["auto", "robot", "smpl"], default="auto")
    parser.add_argument("--name", help="Override output motion name")
    parser.add_argument("--robot", choices=["g1"], default="g1")
    parser.add_argument("--target-fps", type=float, default=50.0, help="Output reference FPS")
    return parser.parse_args()


def write_csv(path: Path, rows: np.ndarray, headers: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    flat = np.asarray(rows, dtype=np.float32)
    if flat.ndim == 1:
        flat = flat.reshape(-1, 1)
    if flat.ndim > 2:
        flat = flat.reshape(flat.shape[0], -1)
    with path.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(headers)
        for row in flat:
            writer.writerow([f"{float(value):.8f}" for value in row])


def finite_difference(values: np.ndarray, fps: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float32)
    if values.shape[0] < 2:
        return np.zeros_like(values)
    return np.gradient(values, axis=0).astype(np.float32) * np.float32(fps)


def xyzw_to_wxyz(quat: np.ndarray) -> np.ndarray:
    quat = np.asarray(quat, dtype=np.float32)
    if quat.shape[-1] != 4:
        raise ValueError(f"expected quaternion dimension 4, got {quat.shape}")
    return quat[..., [3, 0, 1, 2]]


def normalize_quaternion_xyzw(quat: np.ndarray) -> np.ndarray:
    quat = np.asarray(quat, dtype=np.float32)
    norm = np.linalg.norm(quat, axis=-1, keepdims=True)
    return quat / np.maximum(norm, 1e-8)


def slerp_xyzw(a: np.ndarray, b: np.ndarray, blend: np.ndarray) -> np.ndarray:
    a = normalize_quaternion_xyzw(a)
    b = normalize_quaternion_xyzw(b)
    dot = np.sum(a * b, axis=-1, keepdims=True)
    b = np.where(dot < 0.0, -b, b)
    dot = np.abs(dot)

    blend = np.asarray(blend, dtype=np.float32)[..., None]
    linear = normalize_quaternion_xyzw((1.0 - blend) * a + blend * b)
    theta_0 = np.arccos(np.clip(dot, -1.0, 1.0))
    sin_theta_0 = np.sin(theta_0)
    theta = theta_0 * blend
    sin_theta = np.sin(theta)
    scale_0 = np.cos(theta) - dot * sin_theta / np.maximum(sin_theta_0, 1e-8)
    scale_1 = sin_theta / np.maximum(sin_theta_0, 1e-8)
    spherical = scale_0 * a + scale_1 * b
    return np.where(dot > 0.9995, linear, normalize_quaternion_xyzw(spherical)).astype(np.float32)


def resample_linear(values: np.ndarray, source_fps: float, target_fps: float) -> np.ndarray:
    values = np.asarray(values, dtype=np.float32)
    if values.shape[0] < 2 or abs(source_fps - target_fps) < 1e-6:
        return values.copy()
    duration = (values.shape[0] - 1) / source_fps
    times = np.arange(0.0, duration, 1.0 / target_fps, dtype=np.float32)
    frame_positions = times * source_fps
    idx0 = np.floor(frame_positions).astype(np.int64)
    idx1 = np.minimum(idx0 + 1, values.shape[0] - 1)
    blend = (frame_positions - idx0).astype(np.float32)
    reshape = (blend.shape[0],) + (1,) * (values.ndim - 1)
    return ((1.0 - blend.reshape(reshape)) * values[idx0] + blend.reshape(reshape) * values[idx1]).astype(np.float32)


def resample_quaternion_xyzw(quat: np.ndarray, source_fps: float, target_fps: float) -> np.ndarray:
    quat = np.asarray(quat, dtype=np.float32)
    if quat.shape[0] < 2 or abs(source_fps - target_fps) < 1e-6:
        return normalize_quaternion_xyzw(quat)
    duration = (quat.shape[0] - 1) / source_fps
    times = np.arange(0.0, duration, 1.0 / target_fps, dtype=np.float32)
    frame_positions = times * source_fps
    idx0 = np.floor(frame_positions).astype(np.int64)
    idx1 = np.minimum(idx0 + 1, quat.shape[0] - 1)
    blend = (frame_positions - idx0).astype(np.float32)
    return slerp_xyzw(quat[idx0], quat[idx1], blend)


def mujoco_to_isaaclab_dof(values: np.ndarray) -> np.ndarray:
    values = np.asarray(values, dtype=np.float32)
    if values.shape[-1] != len(G1_MUJOCO_TO_ISAACLAB_DOF):
        raise ValueError(f"expected 29 G1 dof values, got {values.shape[-1]}")
    return values[..., G1_MUJOCO_TO_ISAACLAB_DOF]


def load_pkl(path: Path) -> Any:
    try:
        return joblib.load(path)
    except Exception as exc:
        raise RuntimeError(f"failed to load {path}: {exc}") from exc


def infer_kind(data: Any) -> str:
    if isinstance(data, dict) and "smpl_joints" in data and "pose_aa" in data:
        return "smpl"
    if isinstance(data, dict) and data:
        first = next(iter(data.values()))
        if isinstance(first, dict) and "dof" in first:
            return "robot"
    raise ValueError("could not infer SONIC sample_data kind")


def write_metadata(path: Path, lines: list[str]) -> None:
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def convert_robot_motion(name: str, motion: dict[str, Any], output_root: Path, target_fps: float) -> Path:
    dof_mujoco = np.asarray(motion["dof"], dtype=np.float32)
    source_fps = float(motion.get("fps", 30.0))
    root_trans_raw = np.asarray(motion.get("root_trans_offset"), dtype=np.float32)
    root_rot_xyzw_raw = np.asarray(motion.get("root_rot"), dtype=np.float32)
    smpl_joints_raw = np.asarray(
        motion.get("smpl_joints", np.zeros((dof_mujoco.shape[0], 24, 3))), dtype=np.float32
    )

    if root_trans_raw.shape[0] != dof_mujoco.shape[0] or root_rot_xyzw_raw.shape[0] != dof_mujoco.shape[0]:
        raise ValueError(f"robot motion {name} has inconsistent frame counts")

    out = output_root / "g1" / name
    dof_policy = mujoco_to_isaaclab_dof(resample_linear(dof_mujoco, source_fps, target_fps))
    root_trans = resample_linear(root_trans_raw, source_fps, target_fps)
    root_rot_wxyz = xyzw_to_wxyz(resample_quaternion_xyzw(root_rot_xyzw_raw, source_fps, target_fps))
    smpl_joints = resample_linear(smpl_joints_raw, source_fps, target_fps)
    joint_vel_policy = finite_difference(dof_policy, target_fps)

    write_csv(out / "joint_pos.csv", dof_policy, [f"joint_{i}" for i in range(29)])
    write_csv(out / "joint_vel.csv", joint_vel_policy, [f"joint_vel_{i}" for i in range(29)])
    write_csv(out / "body_pos.csv", root_trans.reshape(root_trans.shape[0], 1, 3), ["root_x", "root_y", "root_z"])
    write_csv(out / "body_quat.csv", root_rot_wxyz, ["root_w", "root_x", "root_y", "root_z"])
    write_csv(out / "smpl_joints.csv", smpl_joints, [f"smpl_{i}_{axis}" for i in range(24) for axis in "xyz"])
    write_metadata(
        out / "metadata.txt",
        [
            f"name: {name}",
            "source: nvidia/GEAR-SONIC sample_data/robot_filtered",
            f"fps: {target_fps:g}",
            f"source_fps: {source_fps:g}",
            f"target_fps: {target_fps:g}",
            f"frames: {dof_policy.shape[0]}",
            "source_joint_order: mujoco_motion_lib",
            "joint_order: isaaclab_policy",
            "root_quat_order: wxyz",
        ],
    )
    return out


def convert_robot(data: dict[str, Any], output_root: Path, name_override: str | None, target_fps: float) -> list[Path]:
    outputs: list[Path] = []
    for name, motion in data.items():
        motion_name = name_override or str(name)
        if not isinstance(motion, dict) or "dof" not in motion:
            raise ValueError(f"robot motion {name} does not contain dof")
        outputs.append(convert_robot_motion(motion_name, motion, output_root, target_fps))
    return outputs


def convert_smpl(data: dict[str, Any], output_root: Path, name: str) -> Path:
    smpl_joints = np.asarray(data["smpl_joints"], dtype=np.float32)
    fps = float(data.get("fps", 50.0))
    out = output_root / "smpl" / name
    write_csv(out / "smpl_joints.csv", smpl_joints, [f"smpl_{i}_{axis}" for i in range(24) for axis in "xyz"])
    if "pose_aa" in data:
        pose_aa = np.asarray(data["pose_aa"], dtype=np.float32)
        write_csv(out / "smpl_pose.csv", pose_aa, [f"pose_{i}" for i in range(pose_aa.reshape(pose_aa.shape[0], -1).shape[1])])
    if "transl" in data:
        transl = np.asarray(data["transl"], dtype=np.float32)
        write_csv(out / "smpl_transl.csv", transl, ["x", "y", "z"])
    write_metadata(
        out / "metadata.txt",
        [
            f"name: {name}",
            "source: nvidia/GEAR-SONIC sample_data/smpl_filtered",
            f"fps: {fps:g}",
            f"frames: {smpl_joints.shape[0]}",
            "smpl_joints: 24x3 flattened per frame",
        ],
    )
    return out


def main() -> int:
    args = parse_args()
    input_path = Path(args.input)
    output_root = Path(args.output_dir)
    data = load_pkl(input_path)
    kind = infer_kind(data) if args.kind == "auto" else args.kind

    if kind == "robot":
        if not isinstance(data, dict):
            raise ValueError("robot sample must be a dict of motions")
        outputs = convert_robot(data, output_root, args.name, args.target_fps)
    else:
        if not isinstance(data, dict) or "smpl_joints" not in data:
            raise ValueError("smpl sample must contain smpl_joints")
        name = args.name or input_path.stem
        outputs = [convert_smpl(data, output_root, name)]

    for output in outputs:
        print(f"wrote: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

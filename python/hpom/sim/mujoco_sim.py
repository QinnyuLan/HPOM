"""MuJoCo backend that speaks the same UDP wire protocol as sdk2-bridge."""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import socket
import time

import numpy as np

from hpom import profiles
from hpom import wire


def monotonic_ns() -> int:
    return time.monotonic_ns()


def repo_root() -> Path:
    return Path(__file__).resolve().parents[3]


def default_model_path(robot: str) -> Path:
    return repo_root() / "models" / f"hpom_{robot}_placeholder.xml"


def placeholder_xml(robot: str, joints: int) -> str:
    body = []
    indent = "    "
    for i in range(joints):
        axis = ("1 0 0", "0 1 0", "0 0 1")[i % 3]
        body.append(f'{indent}<body name="link{i:02d}" pos="0 0 0.03">')
        body.append(f'{indent}  <joint name="j{i:02d}" type="hinge" axis="{axis}"/>')
        body.append(f'{indent}  <geom type="capsule" size="0.015 0.03" rgba="0.1 0.4 0.8 1"/>')
        indent += "  "
    body.extend(f"{'    ' + '  ' * i}</body>" for i in reversed(range(joints)))
    actuators = "\n".join(f'    <motor name="m{i:02d}" joint="j{i:02d}"/>' for i in range(joints))
    return f"""<mujoco model="hpom_{robot}_generated">
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <default>
    <joint damping="0.01" armature="0.01" limited="true" range="-3.14 3.14"/>
    <motor gear="1" ctrllimited="true" ctrlrange="-150 150"/>
  </default>
  <worldbody>
    <light pos="0 0 3"/>
    <geom name="floor" type="plane" size="5 5 0.1" rgba="0.2 0.25 0.28 1"/>
{chr(10).join(body)}
  </worldbody>
  <actuator>
{actuators}
  </actuator>
</mujoco>
"""


def quat_to_rpy_wxyz(q: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = (float(v) for v in q)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--xml", type=Path, help="MuJoCo MJCF/XML path")
    parser.add_argument("--robot", choices=["g1", "h1"], default="g1")
    parser.add_argument("--joints", type=int, help="Joint count override")
    parser.add_argument("--profile", default="auto")
    parser.add_argument("--policy-host", default="127.0.0.1")
    parser.add_argument("--state-port", type=int, default=wire.DEFAULT_STATE_PORT)
    parser.add_argument("--command-port", type=int, default=wire.DEFAULT_COMMAND_PORT)
    parser.add_argument("--rate-hz", type=float, default=500.0, help="UDP bridge/control loop rate")
    parser.add_argument("--physics-rate-hz", type=float, help="MuJoCo physics step rate; defaults to --rate-hz")
    parser.add_argument("--model-order", choices=["native", "policy"], default="native")
    parser.add_argument("--watchdog-ms", type=float, default=20.0)
    parser.add_argument("--duration-s", type=float, default=0.0, help="0 means run forever")
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--viewer-rate-hz", type=float, default=60.0)
    parser.add_argument("--keep-model-timestep", action="store_true")
    parser.add_argument("--qpos-offset", type=int, default=0)
    parser.add_argument("--qvel-offset", type=int, default=0)
    parser.add_argument("--actuator-offset", type=int, default=0)
    parser.add_argument("--free-base", action="store_true", help="Alias for qpos=7, qvel=6")
    parser.add_argument("--root-z", type=float, help="Override initial free-base root height")
    parser.add_argument("--imu-source", choices=["auto", "sensor", "freejoint"], default="auto")
    parser.add_argument("--joint-state-source", choices=["auto", "sensor", "qpos"], default="auto")
    parser.add_argument("--safe-kd", type=float, default=1.0)
    parser.add_argument("--max-tau", type=float, default=150.0)
    parser.add_argument("--print-rate-hz", type=float, default=1.0)
    parser.add_argument("--no-init-default-pose", action="store_true")
    parser.add_argument("--require-finite", action="store_true")
    parser.add_argument("--fail-on-invalid-command", action="store_true")
    parser.add_argument("--min-command-frames", type=int, default=0)
    parser.add_argument("--max-watchdog-blocks", type=int)
    parser.add_argument("--min-base-height", type=float)
    parser.add_argument("--max-base-height", type=float)
    parser.add_argument("--max-abs-roll-pitch", type=float)
    parser.add_argument("--min-base-x-displacement", type=float)
    return parser.parse_args()


class MujocoHpomSim:
    def __init__(self, args: argparse.Namespace) -> None:
        import mujoco

        self.mujoco = mujoco
        self.args = args
        self.robot_type = wire.robot_type_from_name(args.robot)
        requested_joints = args.joints or wire.default_joint_count(self.robot_type)
        if not 0 < requested_joints <= wire.MAX_JOINTS:
            raise ValueError("joint count must be in 1..35")
        self.profile = profiles.load_profile(args.profile, self.robot_type, requested_joints)
        self.joint_count = self.profile.joint_count

        if args.free_base:
            args.qpos_offset = 7
            args.qvel_offset = 6

        if args.xml:
            self.model = mujoco.MjModel.from_xml_path(os.fspath(args.xml))
        else:
            self.model = mujoco.MjModel.from_xml_string(placeholder_xml(args.robot, self.joint_count))
        self.data = mujoco.MjData(self.model)
        physics_rate_hz = args.physics_rate_hz or args.rate_hz
        if physics_rate_hz <= 0.0:
            raise ValueError("physics rate must be positive")

        if args.imu_source in ("auto", "sensor"):
            self.imu_quat_slice = self.sensor_slice(("imu_quat",), 4)
            self.imu_gyro_slice = self.sensor_slice(
                ("imu_gyro", "imu-angular-velocity", "imu-pelvis-angular-velocity"),
                3,
            )
        else:
            self.imu_quat_slice = None
            self.imu_gyro_slice = None
        if not args.keep_model_timestep:
            self.model.opt.timestep = 1.0 / physics_rate_hz
        self.physics_period_ns = int(self.model.opt.timestep * 1_000_000_000)

        self.control_count = min(
            self.joint_count,
            self.model.nu - args.actuator_offset,
            self.model.nq - args.qpos_offset,
            self.model.nv - args.qvel_offset,
        )
        if self.control_count <= 0:
            raise ValueError("model does not expose enough qpos/qvel/actuator dimensions")
        if self.control_count < self.joint_count:
            raise ValueError("model does not expose enough controlled joints for the selected deploy profile")

        self.joint_pos_slices: list[slice] | None = None
        self.joint_vel_slices: list[slice] | None = None
        self.joint_tau_slices: list[slice] | None = None
        if args.joint_state_source in ("auto", "sensor"):
            self.joint_pos_slices = self.actuator_sensor_slices("_pos")
            self.joint_vel_slices = self.actuator_sensor_slices("_vel")
            self.joint_tau_slices = self.actuator_sensor_slices("_torque")
            if args.joint_state_source == "sensor" and (
                self.joint_pos_slices is None or self.joint_vel_slices is None
            ):
                raise ValueError("joint-state-source=sensor requires per-actuator jointpos and jointvel sensors")
        if args.joint_state_source == "qpos":
            self.joint_pos_slices = None
            self.joint_vel_slices = None
            self.joint_tau_slices = None

        if not args.no_init_default_pose:
            q0_policy = np.asarray(self.profile.default_joint_pos[: self.joint_count], dtype=np.float64)
            q0_model = self.policy_to_model(q0_policy)
            lo = args.qpos_offset
            hi = lo + self.control_count
            self.data.qpos[lo:hi] = q0_model[: self.control_count]
            if args.root_z is not None and args.free_base and self.model.nq >= 7:
                self.data.qpos[2] = args.root_z
            self.mujoco.mj_forward(self.model, self.data)

        self.state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.state_addr = (args.policy_host, args.state_port)
        self.command_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.command_sock.bind(("0.0.0.0", args.command_port))
        self.command_sock.setblocking(False)

        self.seq = 0
        self.last_command: wire.PolicyCommandFrame | None = None
        self.last_command_ns = 0
        self.command_frames = 0
        self.invalid_commands = 0
        self.watchdog_blocks = 0
        self.nonfinite_steps = 0
        self.initial_base_x = float(self.data.qpos[0]) if args.free_base and self.model.nq >= 7 else 0.0
        self.initial_base_y = float(self.data.qpos[1]) if args.free_base and self.model.nq >= 7 else 0.0
        self.final_base_x = self.initial_base_x
        self.final_base_y = self.initial_base_y
        self.min_base_height = float("inf")
        self.max_base_height = float("-inf")
        self.final_base_height = 0.0
        self.max_abs_roll_pitch = 0.0
        self.max_abs_q = 0.0
        self.max_abs_dq = 0.0
        self.max_abs_tau = 0.0

    def run(self) -> bool:
        viewer = None
        if self.args.viewer:
            import mujoco.viewer

            viewer = mujoco.viewer.launch_passive(self.model, self.data)

        period_ns = int(1_000_000_000 / self.args.rate_hz)
        stop_ns = None if self.args.duration_s <= 0 else monotonic_ns() + int(self.args.duration_s * 1e9)
        next_ns = monotonic_ns()
        next_physics_ns = next_ns
        print_period_ns = int(1_000_000_000 / self.args.print_rate_hz) if self.args.print_rate_hz > 0 else 0
        next_print_ns = monotonic_ns() + print_period_ns if print_period_ns > 0 else 0
        viewer_period_ns = int(1_000_000_000 / self.args.viewer_rate_hz) if self.args.viewer_rate_hz > 0 else 0
        next_viewer_ns = monotonic_ns() + viewer_period_ns if viewer_period_ns > 0 else 0
        max_physics_steps_per_tick = max(1, int(math.ceil((1.0 / self.model.opt.timestep) / self.args.rate_hz)) + 2)
        print(
            f"hpom-mujoco-sim robot={wire.robot_type_name(self.robot_type)} "
            f"joints={self.joint_count} controlled={self.control_count} "
            f"profile={self.profile.name} model_order={self.args.model_order} "
            f"bridge_rate_hz={self.args.rate_hz:g} physics_dt={self.model.opt.timestep:g} "
            f"state={self.state_addr[0]}:{self.state_addr[1]} command=:{self.args.command_port}"
        )

        while stop_ns is None or monotonic_ns() < stop_ns:
            self.recv_commands()
            self.apply_control()
            now_for_physics = monotonic_ns()
            physics_steps = 0
            while now_for_physics >= next_physics_ns:
                self.mujoco.mj_step(self.model, self.data)
                physics_steps += 1
                next_physics_ns += self.physics_period_ns
                if physics_steps >= max_physics_steps_per_tick:
                    next_physics_ns = now_for_physics + self.physics_period_ns
                    break
            self.update_metrics()
            self.send_state()
            if viewer is not None and (viewer_period_ns == 0 or monotonic_ns() >= next_viewer_ns):
                viewer.sync()
                if viewer_period_ns > 0:
                    next_viewer_ns = monotonic_ns() + viewer_period_ns

            now = monotonic_ns()
            if print_period_ns > 0 and now >= next_print_ns:
                self.print_progress()
                next_print_ns = now + print_period_ns

            next_ns += period_ns
            sleep_ns = next_ns - monotonic_ns()
            if sleep_ns > 0:
                time.sleep(sleep_ns / 1e9)

        if viewer is not None:
            viewer.close()
        ok, errors = self.validation_result()
        self.print_summary(ok, errors)
        return ok

    def print_progress(self) -> None:
        print(
            f"sim_time={self.data.time:.3f} seq={self.seq} "
            f"commands={self.command_frames} invalid={self.invalid_commands} "
            f"watchdog_blocks={self.watchdog_blocks} "
            f"base_x={self.final_base_x:.3f} "
            f"base_z={self.final_base_height:.3f} "
            f"max_abs_roll_pitch={self.max_abs_roll_pitch:.3f}"
        )

    def update_metrics(self) -> None:
        arrays = (self.data.qpos, self.data.qvel, self.data.ctrl)
        if not all(np.all(np.isfinite(values)) for values in arrays):
            self.nonfinite_steps += 1

        q_policy = self.model_to_policy(self.joint_q_model())
        dq_policy = self.model_to_policy(self.joint_dq_model())
        ctrl_lo = self.args.actuator_offset
        ctrl_hi = ctrl_lo + self.control_count
        tau_policy = self.model_to_policy(self.data.ctrl[ctrl_lo:ctrl_hi])
        self.max_abs_q = max(self.max_abs_q, float(np.max(np.abs(q_policy))) if q_policy.size else 0.0)
        self.max_abs_dq = max(self.max_abs_dq, float(np.max(np.abs(dq_policy))) if dq_policy.size else 0.0)
        self.max_abs_tau = max(self.max_abs_tau, float(np.max(np.abs(tau_policy))) if tau_policy.size else 0.0)

        if self.args.free_base and self.model.nq >= 7:
            self.final_base_x = float(self.data.qpos[0])
            self.final_base_y = float(self.data.qpos[1])
            self.final_base_height = float(self.data.qpos[2])
            self.min_base_height = min(self.min_base_height, self.final_base_height)
            self.max_base_height = max(self.max_base_height, self.final_base_height)
            roll, pitch, _yaw = quat_to_rpy_wxyz(np.asarray(self.data.qpos[3:7], dtype=np.float64))
            self.max_abs_roll_pitch = max(self.max_abs_roll_pitch, abs(roll), abs(pitch))
        else:
            self.final_base_height = 0.0
            self.min_base_height = min(self.min_base_height, 0.0)
            self.max_base_height = max(self.max_base_height, 0.0)

    def validation_result(self) -> tuple[bool, list[str]]:
        errors: list[str] = []
        if self.args.require_finite and self.nonfinite_steps > 0:
            errors.append(f"nonfinite_steps={self.nonfinite_steps}")
        if self.args.fail_on_invalid_command and self.invalid_commands > 0:
            errors.append(f"invalid_commands={self.invalid_commands}")
        if self.command_frames < self.args.min_command_frames:
            errors.append(f"command_frames={self.command_frames} < {self.args.min_command_frames}")
        if self.args.max_watchdog_blocks is not None and self.watchdog_blocks > self.args.max_watchdog_blocks:
            errors.append(f"watchdog_blocks={self.watchdog_blocks} > {self.args.max_watchdog_blocks}")
        if self.args.min_base_height is not None and self.min_base_height < self.args.min_base_height:
            errors.append(f"min_base_height={self.min_base_height:.3f} < {self.args.min_base_height:.3f}")
        if self.args.max_base_height is not None and self.max_base_height > self.args.max_base_height:
            errors.append(f"max_base_height={self.max_base_height:.3f} > {self.args.max_base_height:.3f}")
        if (
            self.args.max_abs_roll_pitch is not None
            and self.max_abs_roll_pitch > self.args.max_abs_roll_pitch
        ):
            errors.append(
                f"max_abs_roll_pitch={self.max_abs_roll_pitch:.3f} > "
                f"{self.args.max_abs_roll_pitch:.3f}"
            )
        base_x_displacement = self.final_base_x - self.initial_base_x
        if (
            self.args.min_base_x_displacement is not None
            and base_x_displacement < self.args.min_base_x_displacement
        ):
            errors.append(
                f"base_x_displacement={base_x_displacement:.3f} < "
                f"{self.args.min_base_x_displacement:.3f}"
            )
        return not errors, errors

    def print_summary(self, ok: bool, errors: list[str]) -> None:
        min_base = self.min_base_height if math.isfinite(self.min_base_height) else 0.0
        max_base = self.max_base_height if math.isfinite(self.max_base_height) else 0.0
        base_x_displacement = self.final_base_x - self.initial_base_x
        base_y_displacement = self.final_base_y - self.initial_base_y
        print(
            f"sim_summary status={'PASS' if ok else 'FAIL'} "
            f"sim_time={self.data.time:.3f} seq={self.seq} commands={self.command_frames} "
            f"invalid={self.invalid_commands} watchdog_blocks={self.watchdog_blocks} "
            f"nonfinite_steps={self.nonfinite_steps} "
            f"base_x_final={self.final_base_x:.3f} base_y_final={self.final_base_y:.3f} "
            f"base_x_displacement={base_x_displacement:.3f} "
            f"base_y_displacement={base_y_displacement:.3f} "
            f"base_z_min={min_base:.3f} base_z_max={max_base:.3f} "
            f"base_z_final={self.final_base_height:.3f} "
            f"max_abs_roll_pitch={self.max_abs_roll_pitch:.3f} "
            f"max_abs_q={self.max_abs_q:.3f} max_abs_dq={self.max_abs_dq:.3f} "
            f"max_abs_tau={self.max_abs_tau:.3f}"
        )
        for error in errors:
            print(f"sim_validation_error {error}")

    def recv_commands(self) -> None:
        while True:
            try:
                packet, _addr = self.command_sock.recvfrom(wire.HEADER_STRUCT.size + wire.COMMAND_STRUCT.size)
            except BlockingIOError:
                return
            try:
                _seq, _timestamp_ns, command = wire.PolicyCommandFrame.from_packet(packet)
            except ValueError as exc:
                self.invalid_commands += 1
                print(f"warning: invalid command frame: {exc}")
                continue
            self.last_command = command
            self.last_command_ns = monotonic_ns()
            self.command_frames += 1

    def joint_q_model(self) -> np.ndarray:
        if self.joint_pos_slices is not None:
            return self.read_sensor_slices(self.joint_pos_slices)
        lo = self.args.qpos_offset
        hi = lo + self.control_count
        return self.data.qpos[lo:hi]

    def joint_dq_model(self) -> np.ndarray:
        if self.joint_vel_slices is not None:
            return self.read_sensor_slices(self.joint_vel_slices)
        lo = self.args.qvel_offset
        hi = lo + self.control_count
        return self.data.qvel[lo:hi]

    def joint_tau_model(self) -> np.ndarray:
        if self.joint_tau_slices is not None:
            return self.read_sensor_slices(self.joint_tau_slices)
        ctrl_lo = self.args.actuator_offset
        ctrl_hi = ctrl_lo + self.control_count
        return self.data.ctrl[ctrl_lo:ctrl_hi]

    def model_to_policy(self, values: np.ndarray) -> np.ndarray:
        values = np.asarray(values, dtype=np.float64)
        if self.args.model_order == "policy":
            return values[: self.joint_count].copy()
        policy = np.zeros(self.joint_count, dtype=np.float64)
        for policy_idx, native_idx in enumerate(self.profile.joint_ids_map):
            if native_idx < values.shape[0]:
                policy[policy_idx] = values[native_idx]
        return policy

    def policy_to_model(self, values: np.ndarray) -> np.ndarray:
        values = np.asarray(values, dtype=np.float64)
        if self.args.model_order == "policy":
            return values[: self.control_count].copy()
        model = np.zeros(self.control_count, dtype=np.float64)
        for policy_idx, native_idx in enumerate(self.profile.joint_ids_map):
            if native_idx < model.shape[0] and policy_idx < values.shape[0]:
                model[native_idx] = values[policy_idx]
        return model

    def sensor_slice(self, names: tuple[str, ...], expected_dim: int) -> slice | None:
        for name in names:
            sensor_id = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_SENSOR, name)
            if sensor_id < 0:
                continue
            dim = int(self.model.sensor_dim[sensor_id])
            if dim < expected_dim:
                continue
            adr = int(self.model.sensor_adr[sensor_id])
            return slice(adr, adr + expected_dim)
        return None

    def actuator_sensor_slices(self, suffix: str) -> list[slice] | None:
        slices: list[slice] = []
        for actuator_index in range(self.args.actuator_offset, self.args.actuator_offset + self.control_count):
            actuator_name = self.mujoco.mj_id2name(
                self.model,
                self.mujoco.mjtObj.mjOBJ_ACTUATOR,
                actuator_index,
            )
            if not actuator_name:
                return None
            sensor = self.sensor_slice((f"{actuator_name}{suffix}",), 1)
            if sensor is None:
                return None
            slices.append(sensor)
        return slices

    def read_sensor_slices(self, slices: list[slice]) -> np.ndarray:
        return np.asarray([self.data.sensordata[s][0] for s in slices], dtype=np.float64)

    def apply_control(self) -> None:
        q_policy = self.model_to_policy(self.joint_q_model())
        dq_policy = self.model_to_policy(self.joint_dq_model())
        now = monotonic_ns()
        fresh = (
            self.last_command is not None
            and now - self.last_command_ns <= int(self.args.watchdog_ms * 1_000_000)
            and self.last_command.enable != 0
            and self.last_command.estop == 0
        )

        if fresh:
            cmd = self.last_command
            q_des = np.asarray(cmd.q_des[: self.joint_count], dtype=np.float64)
            dq_des = np.asarray(cmd.dq_des[: self.joint_count], dtype=np.float64)
            kp = np.asarray(cmd.kp[: self.joint_count], dtype=np.float64)
            kd = np.asarray(cmd.kd[: self.joint_count], dtype=np.float64)
            tau_ff = np.asarray(cmd.tau_ff[: self.joint_count], dtype=np.float64)
            tau_policy = kp * (q_des - q_policy) + kd * (dq_des - dq_policy) + tau_ff
        else:
            if self.last_command is not None:
                self.watchdog_blocks += 1
            tau_policy = -self.args.safe_kd * dq_policy

        tau = np.clip(self.policy_to_model(tau_policy), -self.args.max_tau, self.args.max_tau)
        lo = self.args.actuator_offset
        hi = lo + self.control_count
        self.data.ctrl[lo:hi] = tau

    def send_state(self) -> None:
        q = np.zeros(wire.MAX_JOINTS, dtype=np.float32)
        dq = np.zeros(wire.MAX_JOINTS, dtype=np.float32)
        tau_est = np.zeros(wire.MAX_JOINTS, dtype=np.float32)
        q_policy = self.model_to_policy(self.joint_q_model())
        dq_policy = self.model_to_policy(self.joint_dq_model())
        q[: self.joint_count] = q_policy
        dq[: self.joint_count] = dq_policy
        tau_policy = self.model_to_policy(self.joint_tau_model())
        tau_est[: self.joint_count] = tau_policy

        quaternion = [1.0, 0.0, 0.0, 0.0]
        gyroscope = [0.0, 0.0, 0.0]
        if self.imu_quat_slice is not None:
            quaternion = [float(v) for v in self.data.sensordata[self.imu_quat_slice]]
        elif self.args.free_base and self.model.nq >= 7:
            quaternion = [float(v) for v in self.data.qpos[3:7]]
        if self.imu_gyro_slice is not None:
            gyroscope = [float(v) for v in self.data.sensordata[self.imu_gyro_slice]]
        elif self.args.free_base and self.model.nv >= 6:
            gyroscope = [float(v) for v in self.data.qvel[3:6]]
        rpy = list(quat_to_rpy_wxyz(np.asarray(quaternion, dtype=np.float64)))

        self.seq += 1
        frame = wire.RobotStateFrame(
            robot_type=self.robot_type,
            joint_count=self.joint_count,
            mode_pr=0,
            mode_machine=1,
            tick=self.seq & 0xFFFFFFFF,
            quaternion=quaternion,
            gyroscope=gyroscope,
            accelerometer=[0.0, 0.0, 0.0],
            rpy=rpy,
            q=q.tolist(),
            dq=dq.tolist(),
            tau_est=tau_est.tolist(),
            source_timestamp_ns=monotonic_ns(),
        )
        packet = frame.to_packet(self.seq, monotonic_ns())
        self.state_sock.sendto(packet, self.state_addr)


def main() -> int:
    args = parse_args()
    sim = MujocoHpomSim(args)
    return 0 if sim.run() else 2


if __name__ == "__main__":
    raise SystemExit(main())

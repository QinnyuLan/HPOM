"""HPOM UDP wire protocol helpers shared by Python simulation tools."""

from __future__ import annotations

from dataclasses import dataclass, field
import binascii
import struct
from typing import ClassVar

MAX_JOINTS = 35
WIRE_MAGIC = 0x4D4F5048
WIRE_VERSION = 1
DEFAULT_STATE_PORT = 46000
DEFAULT_COMMAND_PORT = 46001

FRAME_ROBOT_STATE = 1
FRAME_POLICY_COMMAND = 2

ROBOT_UNKNOWN = 0
ROBOT_G1 = 1
ROBOT_H1 = 2

HEADER_STRUCT = struct.Struct("<IHHQQHHI")
STATE_STRUCT = struct.Struct("<BBBBI4f3f3f3f35f35f35fIfQ")
COMMAND_STRUCT = struct.Struct("<BBBBQBBBB35f35f35f35f35f")


def robot_type_from_name(name: str) -> int:
    lowered = name.lower()
    if lowered == "g1":
        return ROBOT_G1
    if lowered == "h1":
        return ROBOT_H1
    raise ValueError(f"unsupported robot type: {name}")


def robot_type_name(robot_type: int) -> str:
    if robot_type == ROBOT_G1:
        return "g1"
    if robot_type == ROBOT_H1:
        return "h1"
    return "unknown"


def default_joint_count(robot_type: int) -> int:
    if robot_type == ROBOT_G1:
        return 29
    if robot_type == ROBOT_H1:
        return 27
    return 0


def crc32(payload: bytes) -> int:
    return binascii.crc32(payload) & 0xFFFFFFFF


def pack_header(seq: int, timestamp_ns: int, frame_type: int, payload: bytes) -> bytes:
    return HEADER_STRUCT.pack(
        WIRE_MAGIC,
        WIRE_VERSION,
        HEADER_STRUCT.size,
        seq,
        timestamp_ns,
        frame_type,
        len(payload),
        crc32(payload),
    )


def unpack_header(data: bytes) -> tuple[int, int, int, int, int]:
    if len(data) < HEADER_STRUCT.size:
        raise ValueError("packet is smaller than HPOM header")
    magic, version, header_size, seq, timestamp_ns, frame_type, payload_size, payload_crc = (
        HEADER_STRUCT.unpack_from(data)
    )
    if magic != WIRE_MAGIC:
        raise ValueError("invalid HPOM magic")
    if version != WIRE_VERSION:
        raise ValueError(f"unsupported HPOM wire version: {version}")
    if header_size != HEADER_STRUCT.size:
        raise ValueError(f"unexpected HPOM header size: {header_size}")
    if len(data) != header_size + payload_size:
        raise ValueError(f"packet size mismatch: got {len(data)}, payload {payload_size}")
    payload = data[header_size:]
    if crc32(payload) != payload_crc:
        raise ValueError("payload CRC mismatch")
    return seq, timestamp_ns, frame_type, payload_crc, payload_size


def pad(values: list[float] | tuple[float, ...], n: int = MAX_JOINTS) -> list[float]:
    out = list(values[:n])
    if len(out) < n:
        out.extend([0.0] * (n - len(out)))
    return out


@dataclass(slots=True)
class RobotStateFrame:
    robot_type: int
    joint_count: int
    mode_pr: int = 0
    mode_machine: int = 0
    tick: int = 0
    quaternion: list[float] = field(default_factory=lambda: [1.0, 0.0, 0.0, 0.0])
    gyroscope: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    accelerometer: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    rpy: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    q: list[float] = field(default_factory=lambda: [0.0] * MAX_JOINTS)
    dq: list[float] = field(default_factory=lambda: [0.0] * MAX_JOINTS)
    tau_est: list[float] = field(default_factory=lambda: [0.0] * MAX_JOINTS)
    error_flags: int = 0
    battery: float = 0.0
    source_timestamp_ns: int = 0

    frame_type: ClassVar[int] = FRAME_ROBOT_STATE

    def payload_bytes(self) -> bytes:
        return STATE_STRUCT.pack(
            self.robot_type,
            self.joint_count,
            self.mode_pr,
            self.mode_machine,
            self.tick,
            *pad(self.quaternion, 4),
            *pad(self.gyroscope, 3),
            *pad(self.accelerometer, 3),
            *pad(self.rpy, 3),
            *pad(self.q),
            *pad(self.dq),
            *pad(self.tau_est),
            self.error_flags,
            self.battery,
            self.source_timestamp_ns,
        )

    def to_packet(self, seq: int, timestamp_ns: int) -> bytes:
        payload = self.payload_bytes()
        return pack_header(seq, timestamp_ns, self.frame_type, payload) + payload


@dataclass(slots=True)
class PolicyCommandFrame:
    robot_type: int
    joint_count: int
    enable: int = 0
    estop: int = 0
    ack_seq: int = 0
    mode_pr: int = 0
    mode_machine: int = 0
    q_des: list[float] = field(default_factory=lambda: [0.0] * MAX_JOINTS)
    dq_des: list[float] = field(default_factory=lambda: [0.0] * MAX_JOINTS)
    kp: list[float] = field(default_factory=lambda: [0.0] * MAX_JOINTS)
    kd: list[float] = field(default_factory=lambda: [0.0] * MAX_JOINTS)
    tau_ff: list[float] = field(default_factory=lambda: [0.0] * MAX_JOINTS)

    frame_type: ClassVar[int] = FRAME_POLICY_COMMAND

    @classmethod
    def from_packet(cls, data: bytes) -> tuple[int, int, "PolicyCommandFrame"]:
        seq, timestamp_ns, frame_type, _payload_crc, payload_size = unpack_header(data)
        if frame_type != FRAME_POLICY_COMMAND:
            raise ValueError(f"unexpected frame type: {frame_type}")
        if payload_size != COMMAND_STRUCT.size:
            raise ValueError(f"unexpected command payload size: {payload_size}")
        payload = data[HEADER_STRUCT.size :]
        unpacked = COMMAND_STRUCT.unpack(payload)
        robot_type, joint_count, enable, estop, ack_seq = unpacked[:5]
        mode_pr, mode_machine = unpacked[5], unpacked[6]
        cursor = 9
        q_des = list(unpacked[cursor : cursor + MAX_JOINTS])
        cursor += MAX_JOINTS
        dq_des = list(unpacked[cursor : cursor + MAX_JOINTS])
        cursor += MAX_JOINTS
        kp = list(unpacked[cursor : cursor + MAX_JOINTS])
        cursor += MAX_JOINTS
        kd = list(unpacked[cursor : cursor + MAX_JOINTS])
        cursor += MAX_JOINTS
        tau_ff = list(unpacked[cursor : cursor + MAX_JOINTS])
        return seq, timestamp_ns, cls(
            robot_type=robot_type,
            joint_count=joint_count,
            enable=enable,
            estop=estop,
            ack_seq=ack_seq,
            mode_pr=mode_pr,
            mode_machine=mode_machine,
            q_des=q_des,
            dq_des=dq_des,
            kp=kp,
            kd=kd,
            tau_ff=tau_ff,
        )


assert HEADER_STRUCT.size == 32
assert STATE_STRUCT.size == 496
assert COMMAND_STRUCT.size == 716

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace hpom {

constexpr uint32_t kWireMagic = 0x4D4F5048U;  // "HPOM" on little-endian hosts.
constexpr uint16_t kWireVersion = 1;
constexpr std::size_t kMaxJoints = 35;
constexpr uint16_t kDefaultStatePort = 46000;
constexpr uint16_t kDefaultCommandPort = 46001;

enum class RobotType : uint8_t {
  kUnknown = 0,
  kG1 = 1,
  kH1 = 2,
};

enum class FrameType : uint16_t {
  kRobotState = 1,
  kPolicyCommand = 2,
};

#pragma pack(push, 1)
struct WireHeader {
  uint32_t magic = kWireMagic;
  uint16_t version = kWireVersion;
  uint16_t header_size = sizeof(WireHeader);
  uint64_t seq = 0;
  uint64_t timestamp_ns = 0;
  uint16_t frame_type = 0;
  uint16_t payload_size = 0;
  uint32_t crc32 = 0;
};

struct RobotStatePayload {
  uint8_t robot_type = static_cast<uint8_t>(RobotType::kUnknown);
  uint8_t joint_count = 0;
  uint8_t mode_pr = 0;
  uint8_t mode_machine = 0;
  uint32_t tick = 0;
  float quaternion[4] = {};
  float gyroscope[3] = {};
  float accelerometer[3] = {};
  float rpy[3] = {};
  float q[kMaxJoints] = {};
  float dq[kMaxJoints] = {};
  float tau_est[kMaxJoints] = {};
  uint32_t error_flags = 0;
  float battery = 0.0F;
  uint64_t source_timestamp_ns = 0;
};

struct PolicyCommandPayload {
  uint8_t robot_type = static_cast<uint8_t>(RobotType::kUnknown);
  uint8_t joint_count = 0;
  uint8_t enable = 0;
  uint8_t estop = 0;
  uint64_t ack_seq = 0;
  uint8_t mode_pr = 0;
  uint8_t mode_machine = 0;
  uint8_t reserved[2] = {};
  float q_des[kMaxJoints] = {};
  float dq_des[kMaxJoints] = {};
  float kp[kMaxJoints] = {};
  float kd[kMaxJoints] = {};
  float tau_ff[kMaxJoints] = {};
};

template <typename Payload>
struct WirePacket {
  WireHeader header;
  Payload payload;
};
#pragma pack(pop)

static_assert(sizeof(WireHeader) == 32, "wire header must remain fixed size");
static_assert(std::is_standard_layout<RobotStatePayload>::value, "state payload must be standard layout");
static_assert(std::is_standard_layout<PolicyCommandPayload>::value, "command payload must be standard layout");

inline uint32_t crc32_ieee(const void* data, std::size_t len) {
  const auto* bytes = static_cast<const uint8_t*>(data);
  uint32_t crc = 0xFFFFFFFFU;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      const uint32_t mask = 0U - (crc & 1U);
      crc = (crc >> 1U) ^ (0xEDB88320U & mask);
    }
  }
  return ~crc;
}

template <typename Payload>
inline WirePacket<Payload> make_packet(FrameType frame_type, uint64_t seq, uint64_t timestamp_ns,
                                       const Payload& payload) {
  WirePacket<Payload> packet{};
  packet.header.magic = kWireMagic;
  packet.header.version = kWireVersion;
  packet.header.header_size = sizeof(WireHeader);
  packet.header.seq = seq;
  packet.header.timestamp_ns = timestamp_ns;
  packet.header.frame_type = static_cast<uint16_t>(frame_type);
  packet.header.payload_size = static_cast<uint16_t>(sizeof(Payload));
  packet.payload = payload;
  packet.header.crc32 = crc32_ieee(&packet.payload, sizeof(Payload));
  return packet;
}

template <typename Payload>
inline bool validate_packet(const WirePacket<Payload>& packet, FrameType expected_type) {
  if (packet.header.magic != kWireMagic || packet.header.version != kWireVersion) {
    return false;
  }
  if (packet.header.header_size != sizeof(WireHeader) ||
      packet.header.frame_type != static_cast<uint16_t>(expected_type) ||
      packet.header.payload_size != sizeof(Payload)) {
    return false;
  }
  return packet.header.crc32 == crc32_ieee(&packet.payload, sizeof(Payload));
}

inline RobotType parse_robot_type(const char* value) {
  if (value == nullptr) {
    return RobotType::kUnknown;
  }
  if (std::strcmp(value, "g1") == 0 || std::strcmp(value, "G1") == 0) {
    return RobotType::kG1;
  }
  if (std::strcmp(value, "h1") == 0 || std::strcmp(value, "H1") == 0) {
    return RobotType::kH1;
  }
  return RobotType::kUnknown;
}

inline std::size_t default_joint_count(RobotType robot) {
  switch (robot) {
    case RobotType::kG1:
      return 29;
    case RobotType::kH1:
      return 27;
    default:
      return 0;
  }
}

inline const char* robot_type_name(RobotType robot) {
  switch (robot) {
    case RobotType::kG1:
      return "g1";
    case RobotType::kH1:
      return "h1";
    default:
      return "unknown";
  }
}

}  // namespace hpom

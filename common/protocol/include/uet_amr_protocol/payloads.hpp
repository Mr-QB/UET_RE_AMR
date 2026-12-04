/**
 * @file payloads.hpp
 * @brief The data of each packet type, with pack() and unpack() to and from the 20-byte payload.
 *
 * pack() fills all 20 payload bytes (unused ones are zero); unpack() ignores the reserved bytes.
 * Two payload values are equal when they put the same bytes on the wire.
 */

#ifndef UET_AMR_PROTOCOL__PAYLOADS_HPP_
#define UET_AMR_PROTOCOL__PAYLOADS_HPP_

#include <cstdint>

#include "uet_amr_protocol/frame.hpp"

namespace uet_amr {

// MotionCommand: how to move.

namespace command_flag {
inline constexpr std::uint16_t kEnable = 0x0001;      // motors may run
inline constexpr std::uint16_t kBrakeHold = 0x0002;   // hold at zero speed instead of coasting
inline constexpr std::uint16_t kClearFault = 0x0004;  // clear latched faults (on the 0 -> 1 edge)
inline constexpr std::uint16_t kSoftEstop = 0x0008;   // latched stop, cleared only by kClearFault
inline constexpr std::uint16_t kSynthetic = 0x0010;   // made by the ESP32 itself, not by the Jetson
}  // namespace command_flag

struct MotionCommand {
  std::int32_t linear_mm_s = 0;     // forward velocity, mm/s
  std::int32_t angular_mrad_s = 0;  // yaw rate, mrad/s, counter-clockwise positive
  std::uint16_t timeout_ms = 0;     // valid this long after it is RECEIVED; 0 = firmware default
  std::uint16_t flags = 0;          // command_flag::*
  std::uint16_t origin_seq = 0;     // seq of the Jetson frame this command came from

  Payload pack() const;
  static MotionCommand unpack(const Payload& payload);
  friend bool operator==(const MotionCommand& a, const MotionCommand& b) {
    return a.pack() == b.pack();
  }
  friend bool operator!=(const MotionCommand& a, const MotionCommand& b) {
    return !(a == b);
  }
};

// FastFeedback: what the wheels are doing. The frame timestamp is the instant these values were
// MEASURED, on the sender's clock (today: when the ESP32 received them from the motor base; later
// the base could stamp them itself).

enum class ControlState : std::uint8_t {
  kDisabled = 0,
  kRunning = 1,
  kStopping = 2,  // command expired, ramping to zero
  kSafe = 3,      // motors disabled after a timeout
  kFault = 4,
};

namespace base_status {
inline constexpr std::uint32_t kMotorsEnabled = 1u << 0;
inline constexpr std::uint32_t kCommandTimeout = 1u
                                                 << 1;  // the command watchdog stopped the motors
inline constexpr std::uint32_t kEstop = 1u << 2;
inline constexpr std::uint32_t kOvercurrent = 1u << 3;

// bits 8..11: control state; bits 16..23 / 24..31: left / right motor error code
constexpr ControlState control_state(std::uint32_t status) {
  return static_cast<ControlState>((status >> 8) & 0xFu);
}
constexpr std::uint8_t left_error(std::uint32_t status) {
  return static_cast<std::uint8_t>((status >> 16) & 0xFFu);
}
constexpr std::uint8_t right_error(std::uint32_t status) {
  return static_cast<std::uint8_t>((status >> 24) & 0xFFu);
}
}  // namespace base_status

struct FastFeedback {
  std::int32_t left_ticks = 0;  // hall ticks, 90 per wheel revolution, unwrapped, zero at start-up
  std::int32_t right_ticks = 0;
  std::int16_t left_velocity_mrad_s = 0;  // wheel angular velocity, mrad/s
  std::int16_t right_velocity_mrad_s = 0;
  std::uint32_t base_status = 0;      // base_status::*
  std::uint16_t applied_cmd_seq = 0;  // origin_seq of the newest command passed to the base
  std::uint16_t cmd_age_100us = 0;    // age of that command at measurement time, 100 us, saturating

  Payload pack() const;
  static FastFeedback unpack(const Payload& payload);
  friend bool operator==(const FastFeedback& a, const FastFeedback& b) {
    return a.pack() == b.pack();
  }
  friend bool operator!=(const FastFeedback& a, const FastFeedback& b) {
    return !(a == b);
  }
};

// SlowTelemetry: battery and health. Bytes 16..19 of the payload are reserved.

enum class GatewayState : std::uint8_t {
  kBoot = 0,
  kOk = 1,
  kCommandStale = 2,  // no fresh Jetson command: sending safe stop
  kBaseLost = 3,      // no feedback from the motor base
  kFault = 4,
};

namespace system_status {
inline constexpr std::uint16_t kStateMask = 0x000F;  // low nibble: GatewayState
inline constexpr std::uint16_t kJetsonFresh = 1u << 4;
inline constexpr std::uint16_t kBaseLinkOk = 1u << 5;

constexpr GatewayState gateway_state(std::uint16_t status) {
  return static_cast<GatewayState>(status & kStateMask);
}
}  // namespace system_status

namespace fault {
inline constexpr std::uint32_t kBatteryLow = 1u << 0;
inline constexpr std::uint32_t kBatteryCritical = 1u << 1;
inline constexpr std::uint32_t kOverTemperature = 1u << 2;
inline constexpr std::uint32_t kOverCurrent = 1u << 3;
inline constexpr std::uint32_t kCommandTimeout = 1u << 4;
inline constexpr std::uint32_t kBaseLinkLost = 1u << 5;
inline constexpr std::uint32_t kJetsonLinkBad = 1u << 6;  // many CRC errors on the Jetson link
inline constexpr std::uint32_t kEstop = 1u << 7;
inline constexpr std::uint32_t kMotor = 1u << 8;
inline constexpr std::uint32_t kSensor = 1u << 9;
}  // namespace fault

struct SlowTelemetry {
  std::uint16_t battery_mv = 0;
  std::int16_t current_10ma = 0;       // 10 mA per count, positive = discharging
  std::int16_t temperature_0p1c = 0;   // 0.1 degC per count
  std::uint16_t system_status = 0;     // system_status::*
  std::uint32_t fault_flags = 0;       // fault::*
  std::uint16_t jetson_rx_errors = 0;  // ESP32 view of the Jetson link: CRC + invalid, wrapping
  std::uint16_t base_rx_lost = 0;      // ESP32 view of the motor-base link: lost frames, wrapping

  Payload pack() const;
  static SlowTelemetry unpack(const Payload& payload);
  friend bool operator==(const SlowTelemetry& a, const SlowTelemetry& b) {
    return a.pack() == b.pack();
  }
  friend bool operator!=(const SlowTelemetry& a, const SlowTelemetry& b) {
    return !(a == b);
  }
};

// ConfigCommand and ConfigResponse: change or read a setting. Parameter ids are defined by the
// firmware (see README).

/// Who a config command is for. Only the ESP32 is used so far; the motor base is reserved.
enum class Target : std::uint8_t { kEsp32 = 0, kBase = 1 };

enum class ConfigOp : std::uint8_t { kGet = 0, kSet = 1, kSave = 2 };

enum class ConfigStatus : std::uint8_t {
  kOk = 0,
  kUnknownParam,
  kReadOnly,
  kOutOfRange,
  kBusy,
  kBadRequest,
};

struct ConfigCommand {
  Target target = Target::kEsp32;
  ConfigOp op = ConfigOp::kGet;
  std::uint16_t param_id = 0;
  std::int32_t value = 0;  // new value for kSet, ignored otherwise

  Payload pack() const;
  static ConfigCommand unpack(const Payload& payload);
  friend bool operator==(const ConfigCommand& a, const ConfigCommand& b) {
    return a.pack() == b.pack();
  }
  friend bool operator!=(const ConfigCommand& a, const ConfigCommand& b) {
    return !(a == b);
  }
};

struct ConfigResponse {
  Target target = Target::kEsp32;
  ConfigOp op = ConfigOp::kGet;
  std::uint16_t param_id = 0;
  std::int32_t value = 0;  // the value read, or the value now in effect
  ConfigStatus status = ConfigStatus::kOk;
  std::uint16_t request_seq = 0;  // seq of the ConfigCommand this answers

  Payload pack() const;
  static ConfigResponse unpack(const Payload& payload);
  friend bool operator==(const ConfigResponse& a, const ConfigResponse& b) {
    return a.pack() == b.pack();
  }
  friend bool operator!=(const ConfigResponse& a, const ConfigResponse& b) {
    return !(a == b);
  }
};

}  // namespace uet_amr

#endif  // UET_AMR_PROTOCOL__PAYLOADS_HPP_

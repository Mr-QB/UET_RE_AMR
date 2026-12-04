/**
 * @file payloads.hpp
 * @brief The two messages, Command and Feedback, with pack() and unpack() to and from the payload.
 *
 * pack() fills all 22 payload bytes (unused ones are zero); unpack() ignores the reserved bytes.
 * Two messages are equal when they put the same bytes on the wire.
 */

#ifndef UET_AMR_PROTOCOL__PAYLOADS_HPP_
#define UET_AMR_PROTOCOL__PAYLOADS_HPP_

#include <cstdint>

#include "uet_amr_protocol/frame.hpp"

namespace uet_amr {

namespace command_flag {
inline constexpr std::uint8_t kEnable = 0x01;      // motors may run
inline constexpr std::uint8_t kBrakeHold = 0x02;   // hold at zero speed instead of coasting
inline constexpr std::uint8_t kClearFault = 0x04;  // clear latched faults (on the 0 -> 1 edge)
inline constexpr std::uint8_t kEstop = 0x08;       // latched stop, cleared only by kClearFault
}  // namespace command_flag

/// Jetson to ESP32: how to move.
struct Command {
  std::int16_t linear_mm_s = 0;     // forward velocity, mm/s
  std::int16_t angular_mrad_s = 0;  // yaw rate, mrad/s, counter-clockwise positive
  std::uint8_t flags = 0;           // command_flag::*

  Payload pack() const;
  static Command unpack(const Payload& payload);
  friend bool operator==(const Command& a, const Command& b) {
    return a.pack() == b.pack();
  }
  friend bool operator!=(const Command& a, const Command& b) {
    return !(a == b);
  }
};

namespace status {
inline constexpr std::uint16_t kMotorsEnabled = 1u << 0;
inline constexpr std::uint16_t kEstop = 1u << 1;
inline constexpr std::uint16_t kCommandTimeout = 1u << 2;  // the robot was stopped: no commands
inline constexpr std::uint16_t kOvercurrent = 1u << 3;
inline constexpr std::uint16_t kOvertemperature = 1u << 4;
inline constexpr std::uint16_t kBatteryLow = 1u << 5;
inline constexpr std::uint16_t kBaseLinkLost = 1u << 6;  // the motor base stopped responding
inline constexpr std::uint16_t kLeftHallFault = 1u << 7;
inline constexpr std::uint16_t kLeftStalled = 1u << 8;
inline constexpr std::uint16_t kRightHallFault = 1u << 9;
inline constexpr std::uint16_t kRightStalled = 1u << 10;
}  // namespace status

/// The battery values share 3 bytes: 12 bits each, in these steps.
inline constexpr int kBatteryVoltageStepMv = 20;  // unsigned, up to 81.9 V
inline constexpr int kBatteryCurrentStepMa = 20;  // signed, +-40.9 A

/**
 * ESP32 to Jetson: what the base is doing. The frame timestamp is the instant these values were
 * MEASURED, on the sender's clock.
 *
 * The battery values are in mV and mA here; pack() rounds them to the 20 mV and 20 mA steps (and
 * saturates at the ends of the 12-bit range), so unpack() returns the rounded values.
 */
struct Feedback {
  std::int32_t left_ticks = 0;  // hall ticks, 90 per wheel revolution, zero at start-up
  std::int32_t right_ticks = 0;
  std::int16_t left_speed_mrad_s = 0;  // wheel angular velocity, mrad/s
  std::int16_t right_speed_mrad_s = 0;
  std::uint32_t battery_mv = 0;
  std::int32_t battery_ma = 0;  // positive = discharging
  std::int8_t temperature_c = 0;
  std::uint16_t status = 0;       // status::*
  std::uint16_t command_seq = 0;  // seq of the newest command frame the ESP32 has applied

  Payload pack() const;
  static Feedback unpack(const Payload& payload);
  friend bool operator==(const Feedback& a, const Feedback& b) {
    return a.pack() == b.pack();
  }
  friend bool operator!=(const Feedback& a, const Feedback& b) {
    return !(a == b);
  }
};

}  // namespace uet_amr

#endif  // UET_AMR_PROTOCOL__PAYLOADS_HPP_

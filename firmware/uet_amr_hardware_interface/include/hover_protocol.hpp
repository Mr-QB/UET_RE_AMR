/**
 * @file hover_protocol.hpp
 * @brief Hoverboard STM32 USART2 binary protocol (921600 8N1, little-endian).
 */

#ifndef UET_AMR_HARDWARE_INTERFACE__HOVER_PROTOCOL_HPP_
#define UET_AMR_HARDWARE_INTERFACE__HOVER_PROTOCOL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

namespace uet_amr_fw {

inline constexpr int kHoverBaudRate = 921600;
inline constexpr int kHoverRxPin = 16;
inline constexpr int kHoverTxPin = 17;

inline constexpr std::uint16_t kHoverStartFrame = 0xABCDu;
inline constexpr std::int32_t kHoverTicksMod = 9000;
inline constexpr std::size_t kHoverCommandSize = 10;
inline constexpr std::size_t kHoverFeedbackSize = 14;
inline constexpr std::uint32_t kHoverFeedbackPeriodUs = 2000u;  // the STM32 sends at 500 Hz

inline constexpr std::uint8_t kDriveModeSpeed = 0;
inline constexpr std::uint8_t kDriveModeCoast = 1;
inline constexpr std::uint8_t kDriveModeLock = 2;

struct HoverCommand {
  std::int16_t speed_l = 0;
  std::int16_t speed_r = 0;
  std::uint8_t mode = kDriveModeCoast;
};

struct HoverFeedback {
  std::int16_t speed_l_rpm = 0;  // Same unit and range as the command; positive = forward
  std::int16_t speed_r_rpm = 0;
  std::int16_t wheel_l_cnt = 0;
  std::int16_t wheel_r_cnt = 0;
  std::uint16_t seq = 0;
};

using HoverCommandWire = std::array<std::uint8_t, kHoverCommandSize>;

/// Encodes a 10-byte command frame for the hoverboard STM32 controller.
HoverCommandWire encode_hover_command(const HoverCommand& cmd);

/// Incremental byte parser for 14-byte hoverboard feedback frames.
class HoverParser {
 public:
  /// now_us is the local clock when the byte was read.
  bool feed(std::uint8_t byte, std::uint32_t now_us, HoverFeedback& out);

  std::uint32_t rx_packets() const {
    return rx_packets_;
  }

  std::uint32_t dropped_packets() const {
    return dropped_packets_;
  }

  /// STM32 restarts seen: its counter does not match the time that has passed.
  std::uint32_t restarts() const {
    return restarts_;
  }

  std::uint16_t last_missed() const {
    return last_missed_;
  }

  void reset();

 private:
  void count(std::uint16_t seq, std::uint32_t now_us);

  std::array<std::uint8_t, kHoverFeedbackSize> buf_{};
  std::size_t idx_ = 0;
  std::uint8_t prev_byte_ = 0;

  std::uint32_t rx_packets_ = 0;
  std::uint32_t dropped_packets_ = 0;
  std::uint16_t last_missed_ = 0;
  std::uint32_t restarts_ = 0;
  std::uint32_t last_us_ = 0;
  std::uint16_t last_seq_ = 0;
  bool has_seq_ = false;
};

}  // namespace uet_amr_fw

#endif  // UET_AMR_HARDWARE_INTERFACE__HOVER_PROTOCOL_HPP_

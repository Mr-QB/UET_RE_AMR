/**
 * @file bridge.hpp
 * @brief ESP32 hardware bridge translating between uet_amr_protocol (ROS 2) and Hoverboard UART.
 */

#ifndef UET_AMR_HARDWARE_INTERFACE__BRIDGE_HPP_
#define UET_AMR_HARDWARE_INTERFACE__BRIDGE_HPP_

#include <cstddef>
#include <cstdint>

#include "hover_protocol.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace uet_amr_fw {

inline constexpr std::uint32_t kFeedbackPeriodUs = 10000u;     // 100 Hz
inline constexpr std::uint32_t kHoverLinkTimeoutUs = 100000u;  // 100 ms

// Covers max 0.7 m/s + 1.0 rad/s (~107 rpm) and matches int8 feedback; raise up to 1000 when ready.
inline constexpr std::int16_t kMaxCmdRpm = 127;

inline constexpr double kRpmPerRadS = 60.0 / (2.0 * uet_amr::robot::kPi);
inline constexpr double kMradSPerRpm = 1000.0 * 2.0 * uet_amr::robot::kPi / 60.0;

/// Stateful protocol bridge between Jetson (uet_amr_protocol) and STM32 hoverboard controller.
class HardwareBridge {
 public:
  void on_ros_bytes(const std::uint8_t* data, std::size_t len, std::uint32_t now_us);
  void on_hover_bytes(const std::uint8_t* data, std::size_t len, std::uint32_t now_us);

  bool is_command_timed_out(std::uint32_t now_us) const;
  bool is_hover_link_ok(std::uint32_t now_us) const;
  bool is_ros_active(std::uint32_t now_us) const;
  bool motors_enabled(std::uint32_t now_us) const;

  HoverCommand compute_hover_command(std::uint32_t now_us) const;
  bool poll_hover_tx(std::uint32_t now_us, HoverCommandWire& out);
  bool poll_ros_feedback(std::uint32_t now_us, uet_amr::Wire& out);

  const HoverParser& hover_parser() const {
    return hover_parser_;
  }

  const uet_amr::Parser& ros_parser() const {
    return ros_parser_;
  }

  std::int32_t left_ticks() const {
    return left_ticks_;
  }

  std::int32_t right_ticks() const {
    return right_ticks_;
  }

  bool estop_latched() const {
    return estop_latched_;
  }

 private:
  static std::int32_t wrap_mod_delta(std::int16_t curr, std::int16_t prev);
  static std::int16_t clamp_rpm(double rad_s);
  static std::int16_t rpm_to_mrad_s(std::int8_t rpm);

  uet_amr::Parser ros_parser_;
  HoverParser hover_parser_;

  uet_amr::Command last_cmd_{};
  std::uint16_t last_cmd_seq_ = 0;
  std::uint32_t last_cmd_rx_us_ = 0;
  bool have_cmd_ = false;
  bool cmd_dirty_ = false;
  bool prev_clear_fault_ = false;
  bool estop_latched_ = false;

  bool hover_seen_ = false;
  std::uint32_t last_hover_rx_us_ = 0;
  bool have_ticks_ = false;
  std::int16_t prev_wheel_l_ = 0;
  std::int16_t prev_wheel_r_ = 0;
  std::int32_t left_ticks_ = 0;
  std::int32_t right_ticks_ = 0;
  std::int16_t left_speed_mrad_s_ = 0;
  std::int16_t right_speed_mrad_s_ = 0;

  bool hover_tx_started_ = false;
  std::uint32_t next_hover_tx_us_ = 0;

  bool ros_tx_started_ = false;
  std::uint32_t next_ros_tx_us_ = 0;
  std::uint16_t tx_seq_ = 0;
};

}  // namespace uet_amr_fw

#endif  // UET_AMR_HARDWARE_INTERFACE__BRIDGE_HPP_

/**
 * @file hover_motor_base.hpp
 * @brief The motor base for the hoverboard STM32 controller: a MotorBase over the hover UART.
 *
 * It sends the controller one command every 10 ms (never faster: the STM32 takes one frame per
 * idle gap on the line) and turns its feedback into MotorSamples. The gateway above it decides
 * what the wheels should do, including the acceleration limits; this class only speaks the hover
 * protocol.
 */

#ifndef UET_AMR_HARDWARE_INTERFACE__HOVER_MOTOR_BASE_HPP_
#define UET_AMR_HARDWARE_INTERFACE__HOVER_MOTOR_BASE_HPP_

#include <cstddef>
#include <cstdint>

#include "hover_link/limits.h"
#include "hover_protocol.hpp"
#include "uet_amr_gateway/motor_base.hpp"

namespace uet_amr_fw {

/// The UART to the hoverboard controller. Neither call may block.
class ByteStream {
 public:
  virtual ~ByteStream() = default;
  /// Up to max_length bytes that have already arrived; 0 when there are none.
  virtual std::size_t read(std::uint8_t* data, std::size_t max_length) = 0;
  virtual void write(const std::uint8_t* data, std::size_t length) = 0;
};

inline constexpr std::uint32_t kHoverTxPeriodUs = 10000u;      // one command every 10 ms
inline constexpr std::uint32_t kHoverLinkTimeoutUs = 100000u;  // no feedback for this long: gap

// Hard cap on a wheel's speed, rpm, shared with the STM32 (common/hover_link/limits.h). 0.7 m/s
// straight is 81 rpm and a 1 rad/s spin is 26; only both together (107) pass it, and then both
// wheels slow by the same factor.
inline constexpr std::int16_t kMaxCmdRpm = HOVER_MAX_WHEEL_RPM;
// Largest tick change between two accepted frames: 3x the cap, over a 120 ms gap at most.
inline constexpr std::int32_t kMaxTickDelta =
    3 * kMaxCmdRpm * uet_amr::config::kTicksPerRev * (kHoverLinkTimeoutUs / 1000 + 20) / 60000;
// This many rejected frames in a row: the counters really jumped, so take the new ones.
inline constexpr int kRejectsBeforeRebaseline = 3;
inline constexpr double kRpmPerRadS = 60.0 / (2.0 * uet_amr::robot::kPi);
inline constexpr double kMradSPerRpm = 1000.0 * 2.0 * uet_amr::robot::kPi / 60.0;

class HoverMotorBase : public uet_amr_gateway::MotorBase {
 public:
  explicit HoverMotorBase(ByteStream& stream) : stream_(stream) {
  }

  void set_target(const uet_amr_gateway::MotorTarget& target) override {
    target_ = target;
  }

  /// The hover protocol has no message for this.
  void clear_faults() override {
  }

  double max_wheel_rad_s() const override {
    return kMaxCmdRpm / kRpmPerRadS;
  }

  bool update(std::uint32_t now_us, uet_amr_gateway::MotorSample& sample) override;

  static HoverCommand to_command(const uet_amr_gateway::MotorTarget& target);

 private:
  static std::int32_t wrap_mod_delta(std::int16_t current, std::int16_t previous);
  static std::int16_t rpm_to_mrad_s(std::int16_t rpm);
  void send_if_due(std::uint32_t now_us);

  ByteStream& stream_;
  HoverParser parser_;
  uet_amr_gateway::MotorTarget target_;

  // The controller's wheel counters wrap at 9000. A feedback gap (restart, cable) may hide any
  // movement, so the first frame after one only sets the baseline.
  bool have_baseline_ = false;
  int rejected_frames_ = 0;
  bool link_stale_ = true;
  std::uint32_t last_rx_us_ = 0;
  std::int16_t previous_left_ = 0;
  std::int16_t previous_right_ = 0;
  std::int32_t pending_left_ticks_ = 0;
  std::int32_t pending_right_ticks_ = 0;
  std::int16_t left_speed_mrad_s_ = 0;
  std::int16_t right_speed_mrad_s_ = 0;

  bool tx_started_ = false;
  std::uint32_t next_tx_us_ = 0;
};

}  // namespace uet_amr_fw

#endif  // UET_AMR_HARDWARE_INTERFACE__HOVER_MOTOR_BASE_HPP_

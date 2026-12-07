/**
 * @file gateway.hpp
 * @brief The ESP32 end of the Jetson link: takes commands, drives the motor base, sends feedback.
 *
 * No Arduino calls (bytes and clock are arguments), so it runs on a PC.
 * Rules: common/protocol/README.md.
 */

#ifndef UET_AMR_GATEWAY__GATEWAY_HPP_
#define UET_AMR_GATEWAY__GATEWAY_HPP_

#include <cstddef>
#include <cstdint>

#include "uet_amr_gateway/motor_base.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace uet_amr_gateway {

inline constexpr std::uint32_t kFeedbackPeriodUs = 10000;  // 100 Hz
inline constexpr std::uint32_t kBaseTimeoutUs = 200000;    // no sample for this long: link lost

// Wheel accel/decel limits, rad/s^2 (about 0.8 and 1.2 m/s^2). Placeholders until braking is
// measured.
// After the ramp reaches zero the wheels are held (speed 0) until they have really stopped: below
// kHoldReleaseRadS for kHoldSettleUs, or kHoldMaxUs at most.
inline constexpr double kHoldReleaseRadS = 0.5;
inline constexpr std::uint32_t kHoldSettleUs = 50000;
inline constexpr std::uint32_t kHoldMaxUs = 1000000;
inline constexpr double kMaxWheelAccel = 10.0;
inline constexpr double kMaxWheelDecel = 15.0;

class Gateway {
 public:
  explicit Gateway(MotorBase& base) : base_(base) {
  }

  void receive(const std::uint8_t* data, std::size_t length, std::uint32_t now_us);

  /**
   * @brief Run the periodic work; call it as often as possible.
   * @param feedback  filled when this returns true
   * @return true when a feedback frame is due: send it to the Jetson
   */
  bool step(std::uint32_t now_us, uet_amr::Wire& feedback);

  const uet_amr::LinkStats& stats() const {
    return parser_.stats();
  }

  /// True while commands are arriving (as of the last step).
  bool command_fresh() const {
    return command_fresh_;
  }

 private:
  void apply(const uet_amr::Command& command, std::uint16_t seq, std::uint32_t now_us);
  void update_hold(std::uint32_t now_us, bool base_alive);
  uet_amr::Wire make_feedback(std::uint32_t now_us, bool enabled, bool command_fresh,
                              bool base_alive);

  MotorBase& base_;
  uet_amr::Parser parser_;

  // The newest command applied.
  uet_amr::Command command_;
  std::uint16_t command_seq_ = 0;
  std::uint32_t command_rx_us_ = 0;
  bool have_command_ = false;
  bool command_stale_ = false;  // latched: see step()
  bool command_fresh_ = false;
  std::uint8_t last_flags_ = 0;
  bool estop_ = false;

  // Wheel speeds asked of the base, after the ramp.
  double left_rad_s_ = 0.0;
  double right_rad_s_ = 0.0;

  // The base as last measured. Ticks are summed here, so a base restart does not make them jump.
  MotorSample sample_;
  std::int32_t left_ticks_ = 0;
  std::int32_t right_ticks_ = 0;
  std::uint32_t sample_rx_us_ = 0;
  bool have_sample_ = false;
  bool sample_stale_ = false;  // latched: see step()

  std::uint32_t last_step_us_ = 0;
  bool have_step_ = false;
  std::uint32_t next_feedback_us_ = 0;
  bool feedback_started_ = false;

  // Holding at speed 0 after driving, until the wheels have stopped.
  bool was_driving_ = false;
  bool holding_ = false;
  bool settled_ = false;
  std::uint32_t hold_start_us_ = 0;
  std::uint32_t settled_since_us_ = 0;
  std::uint16_t tx_seq_ = 0;
};

}  // namespace uet_amr_gateway

#endif  // UET_AMR_GATEWAY__GATEWAY_HPP_

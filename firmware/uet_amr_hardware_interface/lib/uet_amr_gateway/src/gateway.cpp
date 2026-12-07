/**
 * @file gateway.cpp
 * @brief The ESP32 end of the Jetson link.
 */

#include "uet_amr_gateway/gateway.hpp"

#include <algorithm>
#include <cmath>

namespace uet_amr_gateway {

namespace {
using uet_amr::Command;
namespace flag = uet_amr::command_flag;
namespace status = uet_amr::status;

// Move `current` toward `target` by at most `accel` or `decel` (rad/s^2) over `dt` seconds.
double ramp(double current, double target, double dt) {
  const bool speeding_up = std::fabs(target) > std::fabs(current) && target * current >= 0.0;
  const double step = (speeding_up ? kMaxWheelAccel : kMaxWheelDecel) * dt;
  return current + std::clamp(target - current, -step, step);
}

// Counters wrap, they do not overflow.
std::int32_t add(std::int32_t a, std::int32_t b) {
  return static_cast<std::int32_t>(static_cast<std::uint32_t>(a) + static_cast<std::uint32_t>(b));
}
}  // namespace

void Gateway::receive(const std::uint8_t* data, std::size_t length, std::uint32_t now_us) {
  parser_.feed(data, length, [this, now_us](const uet_amr::Received& rx) {
    // A repeated or late command must not undo a newer one.
    if (rx.seq_event != uet_amr::SeqEvent::kDuplicate &&
        rx.seq_event != uet_amr::SeqEvent::kReordered) {
      apply(Command::unpack(rx.frame.payload), rx.frame.seq, now_us);
    }
  });
}

void Gateway::apply(const Command& command, std::uint16_t seq, std::uint32_t now_us) {
  // E-stop latches. Clear-fault acts on its 0 -> 1 edge, and never lifts an e-stop that arrives in
  // the same frame.
  const bool clear_edge = (command.flags & flag::kClearFault) && !(last_flags_ & flag::kClearFault);
  if (command.flags & flag::kEstop) {
    estop_ = true;
  }
  if (clear_edge) {
    base_.clear_faults();
    estop_ = (command.flags & flag::kEstop) != 0;
  }
  command_ = command;
  command_stale_ = false;
  command_seq_ = seq;
  command_rx_us_ = now_us;
  have_command_ = true;
  last_flags_ = command.flags;
}

bool Gateway::step(std::uint32_t now_us, uet_amr::Wire& feedback) {
  // At most 100 ms, so a long pause does not turn into one huge step.
  const double dt =
      have_step_ ? std::clamp(uet_amr::ts_diff(now_us, last_step_us_) / 1e6, 0.0, 0.1) : 0.0;
  last_step_us_ = now_us;
  have_step_ = true;

  MotorSample sample;
  if (base_.update(now_us, sample)) {
    left_ticks_ = add(left_ticks_, sample.left_tick_delta);
    right_ticks_ = add(right_ticks_, sample.right_tick_delta);
    sample_ = sample;
    sample_rx_us_ = now_us;
    sample_stale_ = false;
    have_sample_ = true;
  }
  // Once stale, stay stale until something new arrives: the 32-bit clock wraps every 71.6 minutes,
  // and an old timestamp must not look recent again.
  if (have_sample_ && uet_amr::expired(now_us, sample_rx_us_, kBaseTimeoutUs)) {
    sample_stale_ = true;
  }
  const bool base_alive = have_sample_ && !sample_stale_;

  // A command that is not renewed is dropped, never repeated.
  if (have_command_ &&
      uet_amr::expired(now_us, command_rx_us_, uet_amr::config::kCommandTimeoutMs * 1000u)) {
    command_stale_ = true;
  }
  const bool fresh = have_command_ && !command_stale_;
  command_fresh_ = fresh;
  const bool enabled = fresh && (command_.flags & flag::kEnable) && !estop_;

  double left_goal = 0.0;
  double right_goal = 0.0;
  if (enabled) {
    uet_amr::robot::to_wheels({command_.linear_mm_s, command_.angular_mrad_s}, left_goal,
                              right_goal);
    // Keep within the base's limit before ramping, so a stop does not wait for a ramp that went
    // past it. Both wheels scale together, which keeps the curve.
    const double fastest = std::max(std::fabs(left_goal), std::fabs(right_goal));
    if (fastest > base_.max_wheel_rad_s()) {
      left_goal *= base_.max_wheel_rad_s() / fastest;
      right_goal *= base_.max_wheel_rad_s() / fastest;
    }
  }
  if (estop_) {
    left_rad_s_ = right_rad_s_ = 0.0;  // stop at once, with the brake on
  } else {
    left_rad_s_ = ramp(left_rad_s_, left_goal, dt);
    right_rad_s_ = ramp(right_rad_s_, right_goal, dt);
  }
  MotorTarget target;
  target.left_rad_s = left_rad_s_;
  target.right_rad_s = right_rad_s_;
  target.enable = enabled || left_rad_s_ != 0.0 || right_rad_s_ != 0.0;
  target.brake_hold = estop_ || (command_.flags & flag::kBrakeHold);
  base_.set_target(target);

  // Feedback goes out on the ESP32's own schedule, whether or not commands arrive.
  if (!feedback_started_) {
    feedback_started_ = true;
    next_feedback_us_ = now_us;
  }
  if (uet_amr::ts_diff(now_us, next_feedback_us_) < 0) {
    return false;
  }
  next_feedback_us_ += kFeedbackPeriodUs;
  if (uet_amr::ts_diff(now_us, next_feedback_us_) > 0) {
    next_feedback_us_ = now_us + kFeedbackPeriodUs;  // far behind: skip ahead, no burst
  }
  feedback = make_feedback(now_us, enabled, fresh, base_alive);
  return true;
}

uet_amr::Wire Gateway::make_feedback(std::uint32_t now_us, bool enabled, bool command_fresh,
                                     bool base_alive) {
  uet_amr::Feedback f;
  f.left_ticks = left_ticks_;
  f.right_ticks = right_ticks_;
  f.left_speed_mrad_s = sample_.left_speed_mrad_s;
  f.right_speed_mrad_s = sample_.right_speed_mrad_s;
  f.battery_mv = sample_.battery_mv;
  f.battery_ma = sample_.battery_ma;
  f.temperature_c = sample_.temperature_c;
  f.status = static_cast<std::uint16_t>(
      (enabled ? status::kMotorsEnabled : 0u) | (estop_ ? status::kEstop : 0u) |
      (command_fresh ? 0u : status::kCommandTimeout) | (base_alive ? 0u : status::kBaseLinkLost) |
      (sample_.faults & kBaseFaultMask));
  f.command_seq = command_seq_;

  uet_amr::Frame frame;
  frame.seq = tx_seq_++;
  frame.timestamp_us = have_sample_ ? sample_.sample_us : now_us;  // when it was measured
  frame.payload = f.pack();
  return uet_amr::encode(frame);
}

}  // namespace uet_amr_gateway

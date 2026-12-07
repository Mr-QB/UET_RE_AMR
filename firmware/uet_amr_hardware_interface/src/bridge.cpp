/**
 * @file bridge.cpp
 * @brief HardwareBridge implementation.
 */

#include "bridge.hpp"

#include <algorithm>
#include <cmath>

namespace uet_amr_fw {

std::int32_t HardwareBridge::wrap_mod_delta(std::int16_t curr, std::int16_t prev) {
  std::int32_t delta = static_cast<std::int32_t>(curr) - static_cast<std::int32_t>(prev);
  if (delta > kHoverTicksMod / 2) {
    delta -= kHoverTicksMod;
  } else if (delta < -(kHoverTicksMod / 2)) {
    delta += kHoverTicksMod;
  }
  return delta;
}

std::int16_t HardwareBridge::clamp_rpm(double rad_s) {
  const long rpm = std::lround(rad_s * kRpmPerRadS);
  const long clamped =
      std::clamp(rpm, static_cast<long>(-kMaxCmdRpm), static_cast<long>(kMaxCmdRpm));
  return static_cast<std::int16_t>(clamped);
}

std::int16_t HardwareBridge::rpm_to_mrad_s(std::int8_t rpm) {
  const long mrad_s = std::lround(static_cast<double>(rpm) * kMradSPerRpm);
  const long clamped =
      std::clamp(mrad_s, static_cast<long>(INT16_MIN), static_cast<long>(INT16_MAX));
  return static_cast<std::int16_t>(clamped);
}

void HardwareBridge::on_ros_bytes(const std::uint8_t* data, std::size_t len, std::uint32_t now_us) {
  ros_parser_.feed(data, len, [this, now_us](const uet_amr::Received& rx) {
    if (rx.seq_event == uet_amr::SeqEvent::kDuplicate ||
        rx.seq_event == uet_amr::SeqEvent::kReordered) {
      return;
    }

    const uet_amr::Command cmd = uet_amr::Command::unpack(rx.frame.payload);
    last_cmd_ = cmd;
    last_cmd_seq_ = rx.frame.seq;
    last_cmd_rx_us_ = now_us;
    have_cmd_ = true;
    cmd_dirty_ = true;

    const bool estop_cmd = (cmd.flags & uet_amr::command_flag::kEstop) != 0;
    const bool clear_cmd = (cmd.flags & uet_amr::command_flag::kClearFault) != 0;
    const bool clear_rising = clear_cmd && !prev_clear_fault_;
    prev_clear_fault_ = clear_cmd;

    if (estop_cmd) {
      estop_latched_ = true;
    } else if (clear_rising) {
      estop_latched_ = false;
    }
  });
}

void HardwareBridge::on_hover_bytes(const std::uint8_t* data, std::size_t len,
                                    std::uint32_t now_us) {
  HoverFeedback fb{};
  for (std::size_t i = 0; i < len; ++i) {
    if (!hover_parser_.feed(data[i], fb)) {
      continue;
    }

    // Check link freshness before updating timestamp so resets do not inject a tick jump.
    const bool rebaseline = !have_ticks_ || !is_hover_link_ok(now_us);
    if (rebaseline) {
      prev_wheel_l_ = fb.wheel_l_cnt;
      prev_wheel_r_ = fb.wheel_r_cnt;
      have_ticks_ = true;
    } else {
      left_ticks_ += wrap_mod_delta(fb.wheel_l_cnt, prev_wheel_l_);
      right_ticks_ += wrap_mod_delta(fb.wheel_r_cnt, prev_wheel_r_);
      prev_wheel_l_ = fb.wheel_l_cnt;
      prev_wheel_r_ = fb.wheel_r_cnt;
    }

    left_speed_mrad_s_ = rpm_to_mrad_s(fb.speed_l_rpm);
    right_speed_mrad_s_ = rpm_to_mrad_s(fb.speed_r_rpm);
    hover_seen_ = true;
    last_hover_rx_us_ = now_us;
  }
}

bool HardwareBridge::is_command_timed_out(std::uint32_t now_us) const {
  return !have_cmd_ ||
         uet_amr::expired(now_us, last_cmd_rx_us_,
                          static_cast<std::uint32_t>(uet_amr::config::kCommandTimeoutMs) * 1000u);
}

bool HardwareBridge::is_hover_link_ok(std::uint32_t now_us) const {
  return hover_seen_ && !uet_amr::expired(now_us, last_hover_rx_us_, kHoverLinkTimeoutUs);
}

bool HardwareBridge::is_ros_active(std::uint32_t now_us) const {
  return !is_command_timed_out(now_us);
}

bool HardwareBridge::motors_enabled(std::uint32_t now_us) const {
  return !estop_latched_ && !is_command_timed_out(now_us) &&
         (last_cmd_.flags & uet_amr::command_flag::kEnable) != 0;
}

HoverCommand HardwareBridge::compute_hover_command(std::uint32_t now_us) const {
  if (estop_latched_) {
    return {0, 0, kDriveModeLock};
  }
  if (!motors_enabled(now_us)) {
    const bool brake_hold =
        have_cmd_ && (last_cmd_.flags & uet_amr::command_flag::kBrakeHold) != 0;
    return {0, 0, brake_hold ? kDriveModeLock : kDriveModeCoast};
  }

  double left_rad_s = 0.0;
  double right_rad_s = 0.0;
  uet_amr::robot::to_wheels({last_cmd_.linear_mm_s, last_cmd_.angular_mrad_s}, left_rad_s,
                            right_rad_s);
  const std::int16_t speed_l = clamp_rpm(left_rad_s);
  const std::int16_t speed_r = clamp_rpm(right_rad_s);

  const bool brake_hold = (last_cmd_.flags & uet_amr::command_flag::kBrakeHold) != 0;
  if (brake_hold && speed_l == 0 && speed_r == 0) {
    return {0, 0, kDriveModeLock};
  }
  return {speed_l, speed_r, kDriveModeSpeed};
}

bool HardwareBridge::poll_hover_tx(std::uint32_t now_us, HoverCommandWire& out) {
  if (!hover_tx_started_) {
    hover_tx_started_ = true;
    next_hover_tx_us_ = now_us;
  }

  const bool due = uet_amr::ts_diff(now_us, next_hover_tx_us_) >= 0;
  if (!cmd_dirty_ && !due) {
    return false;
  }

  if (due) {
    next_hover_tx_us_ += kFeedbackPeriodUs;
    if (uet_amr::ts_diff(now_us, next_hover_tx_us_) >= 0) {
      next_hover_tx_us_ = now_us + kFeedbackPeriodUs;
    }
  }

  cmd_dirty_ = false;
  out = encode_hover_command(compute_hover_command(now_us));
  return true;
}

bool HardwareBridge::poll_ros_feedback(std::uint32_t now_us, uet_amr::Wire& out) {
  if (!ros_tx_started_) {
    ros_tx_started_ = true;
    next_ros_tx_us_ = now_us;
  }

  if (uet_amr::ts_diff(now_us, next_ros_tx_us_) < 0) {
    return false;
  }

  next_ros_tx_us_ += kFeedbackPeriodUs;
  if (uet_amr::ts_diff(now_us, next_ros_tx_us_) >= 0) {
    next_ros_tx_us_ = now_us + kFeedbackPeriodUs;
  }

  const bool hover_ok = is_hover_link_ok(now_us);
  const bool cmd_timeout = is_command_timed_out(now_us);
  const bool enabled = motors_enabled(now_us) && hover_ok;

  uet_amr::Feedback fb;
  fb.left_ticks = left_ticks_;
  fb.right_ticks = right_ticks_;
  fb.left_speed_mrad_s = hover_ok ? left_speed_mrad_s_ : 0;
  fb.right_speed_mrad_s = hover_ok ? right_speed_mrad_s_ : 0;
  // Placeholder values until ESP32 ADC / BMS sensors are wired.
  fb.battery_mv = 0;
  fb.battery_ma = 0;
  fb.temperature_c = 0;

  std::uint16_t st = 0;
  if (enabled) {
    st |= uet_amr::status::kMotorsEnabled;
  }
  if (estop_latched_) {
    st |= uet_amr::status::kEstop;
  }
  if (cmd_timeout) {
    st |= uet_amr::status::kCommandTimeout;
  }
  if (!hover_ok) {
    st |= uet_amr::status::kBaseLinkLost;
  }
  fb.status = st;
  fb.command_seq = last_cmd_seq_;

  uet_amr::Frame frame;
  frame.seq = tx_seq_++;
  frame.timestamp_us = hover_ok ? last_hover_rx_us_ : now_us;
  frame.payload = fb.pack();
  out = uet_amr::encode(frame);
  return true;
}

}  // namespace uet_amr_fw

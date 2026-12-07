/**
 * @file hover_motor_base.cpp
 * @brief The motor base for the hoverboard STM32 controller.
 */

#include "hover_motor_base.hpp"

#include <algorithm>
#include <cmath>

namespace uet_amr_fw {

std::int32_t HoverMotorBase::wrap_mod_delta(std::int16_t current, std::int16_t previous) {
  std::int32_t delta = static_cast<std::int32_t>(current) - static_cast<std::int32_t>(previous);
  if (delta > kHoverTicksMod / 2) {
    delta -= kHoverTicksMod;
  } else if (delta < -(kHoverTicksMod / 2)) {
    delta += kHoverTicksMod;
  }
  return delta;
}

std::int16_t HoverMotorBase::rpm_to_mrad_s(std::int16_t rpm) {
  const long mrad_s = std::lround(static_cast<double>(rpm) * kMradSPerRpm);
  return static_cast<std::int16_t>(
      std::clamp(mrad_s, static_cast<long>(INT16_MIN), static_cast<long>(INT16_MAX)));
}

HoverCommand HoverMotorBase::to_command(const uet_amr_gateway::MotorTarget& target) {
  if (!target.enable) {
    return {0, 0, target.brake_hold ? kDriveModeLock : kDriveModeCoast};
  }

  // If one wheel is over the limit, slow both by the same factor, so the robot keeps its curve.
  double left = target.left_rad_s * kRpmPerRadS;
  double right = target.right_rad_s * kRpmPerRadS;
  const double fastest = std::max(std::fabs(left), std::fabs(right));
  if (fastest > kMaxCmdRpm) {
    left *= kMaxCmdRpm / fastest;
    right *= kMaxCmdRpm / fastest;
  }
  const auto speed_l = static_cast<std::int16_t>(std::lround(left));
  const auto speed_r = static_cast<std::int16_t>(std::lround(right));

  if (target.brake_hold && speed_l == 0 && speed_r == 0) {
    return {0, 0, kDriveModeLock};
  }
  return {speed_l, speed_r, kDriveModeSpeed};
}

bool HoverMotorBase::update(std::uint32_t now_us, uet_amr_gateway::MotorSample& sample) {
  // Once the feedback has gone quiet it stays so until a frame arrives (the clock wraps).
  if (!link_stale_ && uet_amr::expired(now_us, last_rx_us_, kHoverLinkTimeoutUs)) {
    link_stale_ = true;
  }

  bool received = false;
  std::uint8_t bytes[64];
  for (std::size_t count = stream_.read(bytes, sizeof(bytes)); count > 0;
       count = stream_.read(bytes, sizeof(bytes))) {
    for (std::size_t i = 0; i < count; ++i) {
      HoverFeedback feedback;
      if (!parser_.feed(bytes[i], feedback)) {
        continue;
      }
      if (!have_baseline_ || link_stale_) {
        have_baseline_ = true;  // movement during a gap is unknown: start counting from here
      } else {
        pending_left_ticks_ += wrap_mod_delta(feedback.wheel_l_cnt, previous_left_);
        pending_right_ticks_ += wrap_mod_delta(feedback.wheel_r_cnt, previous_right_);
      }
      previous_left_ = feedback.wheel_l_cnt;
      previous_right_ = feedback.wheel_r_cnt;
      left_speed_mrad_s_ = rpm_to_mrad_s(feedback.speed_l_rpm);
      right_speed_mrad_s_ = rpm_to_mrad_s(feedback.speed_r_rpm);
      link_stale_ = false;
      last_rx_us_ = now_us;
      received = true;
    }
  }

  send_if_due(now_us);

  if (!received) {
    return false;
  }
  sample = uet_amr_gateway::MotorSample();
  sample.left_tick_delta = pending_left_ticks_;
  sample.right_tick_delta = pending_right_ticks_;
  sample.left_speed_mrad_s = left_speed_mrad_s_;
  sample.right_speed_mrad_s = right_speed_mrad_s_;
  // The hover protocol carries no battery, temperature or fault data yet.
  sample.sample_us = now_us;
  pending_left_ticks_ = 0;
  pending_right_ticks_ = 0;
  return true;
}

void HoverMotorBase::send_if_due(std::uint32_t now_us) {
  if (!tx_started_) {
    tx_started_ = true;
    next_tx_us_ = now_us;
  }
  if (uet_amr::ts_diff(now_us, next_tx_us_) < 0) {
    return;
  }
  next_tx_us_ += kHoverTxPeriodUs;
  if (uet_amr::ts_diff(now_us, next_tx_us_) > 0) {
    next_tx_us_ = now_us + kHoverTxPeriodUs;  // far behind: skip ahead, no burst
  }
  const HoverCommandWire wire = encode_hover_command(to_command(target_));
  stream_.write(wire.data(), wire.size());
}

}  // namespace uet_amr_fw

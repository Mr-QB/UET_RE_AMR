/**
 * @file simulated_motor_base.hpp
 * @brief A motor base that is only arithmetic: two wheels that follow their target with a lag.
 *
 * It lets the Jetson side be tried on a real ESP32 before the real base is connected, and it is
 * what the gateway's tests run against.
 */

#ifndef UET_AMR_GATEWAY__SIMULATED_MOTOR_BASE_HPP_
#define UET_AMR_GATEWAY__SIMULATED_MOTOR_BASE_HPP_

#include <cmath>
#include <cstdint>

#include "uet_amr_gateway/motor_base.hpp"

namespace uet_amr_gateway {

class SimulatedMotorBase : public MotorBase {
 public:
  void set_target(const MotorTarget& target) override {
    target_ = target;
  }

  void clear_faults() override {
  }

  bool update(std::uint32_t now_us, MotorSample& sample) override {
    const double dt = started_ ? uet_amr::ts_diff(now_us, last_us_) / 1e6 : 0.0;
    started_ = true;
    last_us_ = now_us;

    const double blend = 1.0 - std::exp(-dt / kTimeConstantS);
    left_speed_ += ((target_.enable ? target_.left_rad_s : 0.0) - left_speed_) * blend;
    right_speed_ += ((target_.enable ? target_.right_rad_s : 0.0) - right_speed_) * blend;
    left_angle_ += left_speed_ * dt;
    right_angle_ += right_speed_ * dt;

    const std::int32_t left = ticks(left_angle_);
    const std::int32_t right = ticks(right_angle_);
    sample.left_tick_delta = left - left_ticks_;
    sample.right_tick_delta = right - right_ticks_;
    left_ticks_ = left;
    right_ticks_ = right;
    sample.left_speed_mrad_s = static_cast<std::int16_t>(std::lround(left_speed_ * 1000.0));
    sample.right_speed_mrad_s = static_cast<std::int16_t>(std::lround(right_speed_ * 1000.0));
    sample.battery_mv = 36000;
    sample.battery_ma = 1200;
    sample.temperature_c = 30;
    sample.faults = 0;
    sample.sample_us = now_us;
    return true;
  }

 private:
  static constexpr double kTimeConstantS = 0.05;

  static std::int32_t ticks(double angle_rad) {
    return static_cast<std::int32_t>(std::lround(angle_rad / uet_amr::robot::kRadPerTick));
  }

  MotorTarget target_;
  double left_speed_ = 0.0, right_speed_ = 0.0;
  double left_angle_ = 0.0, right_angle_ = 0.0;
  std::int32_t left_ticks_ = 0, right_ticks_ = 0;
  std::uint32_t last_us_ = 0;
  bool started_ = false;
};

}  // namespace uet_amr_gateway

#endif  // UET_AMR_GATEWAY__SIMULATED_MOTOR_BASE_HPP_

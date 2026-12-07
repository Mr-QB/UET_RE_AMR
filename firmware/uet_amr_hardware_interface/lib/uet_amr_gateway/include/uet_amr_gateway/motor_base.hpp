/**
 * @file motor_base.hpp
 * @brief What the gateway needs from the motor base (the MCU that drives the wheels).
 *
 * The one seam between the gateway and the motor-base code; SimulatedMotorBase stands in for it.
 */

#ifndef UET_AMR_GATEWAY__MOTOR_BASE_HPP_
#define UET_AMR_GATEWAY__MOTOR_BASE_HPP_

#include <cstdint>
#include <limits>

#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace uet_amr_gateway {

/// Fault bits (uet_amr::status) a base may report; others are ignored.
inline constexpr std::uint16_t kBaseFaultMask =
    uet_amr::status::kOvercurrent | uet_amr::status::kOvertemperature |
    uet_amr::status::kBatteryLow | uet_amr::status::kLeftHallFault | uet_amr::status::kLeftStalled |
    uet_amr::status::kRightHallFault | uet_amr::status::kRightStalled;

/// Wheel request: rad/s, forward positive.
struct MotorTarget {
  double left_rad_s = 0.0;
  double right_rad_s = 0.0;
  bool enable = false;      // power the motors
  bool brake_hold = false;  // hold at zero speed, not coast
};

struct MotorSample {
  std::int32_t left_tick_delta = 0;  // hall ticks since last sample
  std::int32_t right_tick_delta = 0;
  std::int16_t left_speed_mrad_s = 0;
  std::int16_t right_speed_mrad_s = 0;
  std::uint32_t battery_mv = 0;
  std::int32_t battery_ma = 0;  // positive = discharging
  std::int8_t temperature_c = 0;
  std::uint16_t faults = 0;     // uet_amr::status bits, see kBaseFaultMask
  std::uint32_t sample_us = 0;  // ESP32 clock, when measured
};

class MotorBase {
 public:
  virtual ~MotorBase() = default;

  /// Called every gateway step; may repeat unchanged.
  virtual void set_target(const MotorTarget& target) = 0;

  /// Fastest wheel speed, rad/s. The gateway stays within it so the ramp cannot wind up.
  virtual double max_wheel_rad_s() const {
    return std::numeric_limits<double>::infinity();
  }

  virtual void clear_faults() = 0;

  /**
   * @brief Periodic work (read the link, etc.).
   * @return true when sample is new; false if the base goes quiet (reported as link lost).
   */
  virtual bool update(std::uint32_t now_us, MotorSample& sample) = 0;
};

}  // namespace uet_amr_gateway

#endif  // UET_AMR_GATEWAY__MOTOR_BASE_HPP_

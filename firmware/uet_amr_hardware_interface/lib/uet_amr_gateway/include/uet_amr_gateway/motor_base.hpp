/**
 * @file motor_base.hpp
 * @brief What the gateway needs from the motor base (the MCU that drives the wheels).
 *
 * This is the one seam between the gateway and the motor-base code: the gateway does not know how
 * the base is reached or what it is. Write a subclass for the real base. SimulatedMotorBase is a
 * stand-in for testing the Jetson side without it.
 */

#ifndef UET_AMR_GATEWAY__MOTOR_BASE_HPP_
#define UET_AMR_GATEWAY__MOTOR_BASE_HPP_

#include <cstdint>
#include <limits>

#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace uet_amr_gateway {

/// The faults a base reports, as uet_amr::status bits. Anything else it sets is ignored.
inline constexpr std::uint16_t kBaseFaultMask =
    uet_amr::status::kOvercurrent | uet_amr::status::kOvertemperature |
    uet_amr::status::kBatteryLow | uet_amr::status::kLeftHallFault | uet_amr::status::kLeftStalled |
    uet_amr::status::kRightHallFault | uet_amr::status::kRightStalled;

/// What the gateway asks of the wheels. Speeds are in rad/s, forward positive.
struct MotorTarget {
  double left_rad_s = 0.0;
  double right_rad_s = 0.0;
  bool enable = false;      // power the motors
  bool brake_hold = false;  // hold the wheels at zero speed instead of letting them coast
};

/// One measurement of the base.
struct MotorSample {
  std::int32_t left_tick_delta = 0;  // hall ticks since the previous sample
  std::int32_t right_tick_delta = 0;
  std::int16_t left_speed_mrad_s = 0;
  std::int16_t right_speed_mrad_s = 0;
  std::uint32_t battery_mv = 0;
  std::int32_t battery_ma = 0;  // positive = discharging
  std::int8_t temperature_c = 0;
  std::uint16_t faults = 0;     // uet_amr::status bits, see kBaseFaultMask
  std::uint32_t sample_us = 0;  // when it was measured, on the ESP32's clock
};

class MotorBase {
 public:
  virtual ~MotorBase() = default;

  /// Where the wheels should go. Called on every gateway step; it may be repeated unchanged.
  virtual void set_target(const MotorTarget& target) = 0;

  /// The fastest a wheel may be asked to turn, in rad/s. The gateway keeps its targets within it,
  /// so the acceleration ramp never winds up beyond what the base can use.
  virtual double max_wheel_rad_s() const {
    return std::numeric_limits<double>::infinity();
  }

  /// Clear the faults the base has latched.
  virtual void clear_faults() = 0;

  /**
   * @brief Do the base's periodic work (read its link, and so on).
   * @return true when sample holds a new measurement. If the base goes quiet, return false; the
   *         gateway reports the link as lost.
   */
  virtual bool update(std::uint32_t now_us, MotorSample& sample) = 0;
};

}  // namespace uet_amr_gateway

#endif  // UET_AMR_GATEWAY__MOTOR_BASE_HPP_

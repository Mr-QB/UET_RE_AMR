/**
 * @file robot.hpp
 * @brief The robot's nominal geometry, and the conversion between wheel speeds and body velocity.
 *
 * Both ends of the link use these numbers: the ROS hardware interface turns wheel speeds into a
 * MotionCommand, and the ESP32 turns the command back into wheel speeds. They are constants here
 * (not ROS parameters), read from common/config.yaml, so the two sides cannot drift apart. The
 * wheel-to-body map is invertible, so calibration done elsewhere (for example the per-wheel radius
 * multipliers of diff_drive_controller) passes through unchanged.
 */

#ifndef UET_AMR_PROTOCOL__ROBOT_HPP_
#define UET_AMR_PROTOCOL__ROBOT_HPP_

#include <cmath>
#include <cstdint>

#include "uet_amr_protocol/config.hpp"

namespace uet_amr {
namespace robot {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kRadPerTick = 2.0 * kPi / config::kTicksPerRev;

/// Body velocity in the units of MotionCommand.
struct Velocity {
  std::int32_t linear_mm_s = 0;
  std::int32_t angular_mrad_s = 0;
};

namespace detail {
inline std::int32_t round_to_int32(double value) {
  if (value >= 2147483647.0)
    return INT32_MAX;
  if (value <= -2147483648.0)
    return INT32_MIN;
  return static_cast<std::int32_t>(std::floor(value + 0.5));
}
}  // namespace detail

/// Wheel angular speeds (rad/s, forward positive) to body velocity, rounded to the protocol units.
inline Velocity to_body(double left_rad_s, double right_rad_s) {
  const double linear_m_s = config::kWheelRadiusM * (left_rad_s + right_rad_s) / 2.0;
  const double angular_rad_s =
      config::kWheelRadiusM * (right_rad_s - left_rad_s) / config::kWheelSeparationM;
  return {detail::round_to_int32(linear_m_s * 1000.0),
          detail::round_to_int32(angular_rad_s * 1000.0)};
}

/// Body velocity to wheel angular speeds (rad/s, forward positive).
inline void to_wheels(const Velocity& v, double& left_rad_s, double& right_rad_s) {
  const double linear_m_s = v.linear_mm_s / 1000.0;
  const double angular_rad_s = v.angular_mrad_s / 1000.0;
  left_rad_s =
      (linear_m_s - angular_rad_s * config::kWheelSeparationM / 2.0) / config::kWheelRadiusM;
  right_rad_s =
      (linear_m_s + angular_rad_s * config::kWheelSeparationM / 2.0) / config::kWheelRadiusM;
}

}  // namespace robot
}  // namespace uet_amr

#endif  // UET_AMR_PROTOCOL__ROBOT_HPP_

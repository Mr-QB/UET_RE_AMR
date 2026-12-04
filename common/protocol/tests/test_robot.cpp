/**
 * @file test_robot.cpp
 * @brief Wheel speeds to body velocity and back: examples and a round trip over many values.
 */

#include <cmath>

#include "test_util.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

void test_robot_geometry() {
  namespace robot = uet_amr::robot;
  namespace config = uet_amr::config;

  // Driving straight at 0.5 m/s: both wheels turn at 0.5 / radius.
  const double wheel = 0.5 / config::kWheelRadiusM;
  robot::Velocity v = robot::to_body(wheel, wheel);
  CHECK_EQ(v.linear_mm_s, 500);
  CHECK_EQ(v.angular_mrad_s, 0);

  // Turning on the spot: wheels in opposite directions; right faster than left is
  // counter-clockwise.
  v = robot::to_body(-1.0, 1.0);
  CHECK_EQ(v.linear_mm_s, 0);
  CHECK(std::fabs(v.angular_mrad_s -
                  2.0 * 1000.0 * config::kWheelRadiusM / config::kWheelSeparationM) <= 1.0);
  CHECK(v.angular_mrad_s > 0);

  // Standing still, and the inverse of a known body velocity.
  v = robot::to_body(0.0, 0.0);
  CHECK_EQ(v.linear_mm_s, 0);
  CHECK_EQ(v.angular_mrad_s, 0);
  double left = 1.0, right = 1.0;
  robot::to_wheels({500, 0}, left, right);
  CHECK(std::fabs(left - wheel) < 1e-9);
  CHECK(std::fabs(right - wheel) < 1e-9);

  // Round trip: wheel speeds to body velocity and back lose no more than the protocol's resolution
  // (1 mm/s and 1 mrad/s), which is a few thousandths of a rad/s at the wheel.
  Rng rng{99u};
  double worst = 0.0;
  for (int i = 0; i < 100000; ++i) {
    const double l = (rng.unit() - 0.5) * 20.0;  // +-10 rad/s, well beyond the robot's top speed
    const double r = (rng.unit() - 0.5) * 20.0;
    double l2 = 0.0, r2 = 0.0;
    robot::to_wheels(robot::to_body(l, r), l2, r2);
    worst = std::fmax(worst, std::fmax(std::fabs(l - l2), std::fabs(r - r2)));
  }
  CHECK(worst < 0.01);

  // Body velocity to wheels and back is exact to the protocol's resolution.
  for (int i = 0; i < 100000; ++i) {
    const robot::Velocity in{static_cast<std::int16_t>(static_cast<int>(rng.next() % 4001) - 2000),
                             static_cast<std::int16_t>(static_cast<int>(rng.next() % 6001) - 3000)};
    double l2 = 0.0, r2 = 0.0;
    robot::to_wheels(in, l2, r2);
    const robot::Velocity out = robot::to_body(l2, r2);
    if (out.linear_mm_s != in.linear_mm_s || out.angular_mrad_s != in.angular_mrad_s) {
      CHECK(0 && "body -> wheels -> body changed the value");
      break;
    }
  }

  // Ticks to angle: one revolution is 90 ticks.
  CHECK(std::fabs(robot::kRadPerTick * config::kTicksPerRev - 2.0 * robot::kPi) < 1e-12);

  // Huge input saturates instead of overflowing.
  v = robot::to_body(1e12, 1e12);
  CHECK_EQ(v.linear_mm_s, INT16_MAX);
  v = robot::to_body(-1e12, -1e12);
  CHECK_EQ(v.linear_mm_s, INT16_MIN);
}

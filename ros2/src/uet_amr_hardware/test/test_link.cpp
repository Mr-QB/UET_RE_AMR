/**
 * @file test_link.cpp
 * @brief The serial port and the Jetson end of the link, against the software ESP32 on a pty.
 *
 * Time is simulated, so a few seconds of traffic run in milliseconds.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "fake_esp32.hpp"
#include "uet_amr_hardware/link.hpp"
#include "uet_amr_hardware/serial_port.hpp"

namespace {

using uet_amr_hardware::Link;
using uet_amr_hardware::testing::FakeEsp32;

// Drives a link and a fake ESP32 together for a number of milliseconds of simulated time.
struct Bench {
  explicit Bench(FakeEsp32::Options options = FakeEsp32::Options()) : esp32(options) {
  }

  bool open() {
    std::string error;
    return link.open(esp32.slave_path(), uet_amr::config::kBaudRate, error);
  }

  Link::Clock::time_point at(int ms) const {
    return Link::Clock::time_point(std::chrono::milliseconds(1000 + ms));
  }

  // command: send a motion command every 10 ms while ms < command_until_ms
  void run(int from_ms, int to_ms, int linear_mm_s, int angular_mrad_s, int command_until_ms) {
    for (int ms = from_ms; ms < to_ms; ++ms) {
      esp32.step(static_cast<std::uint32_t>(ms) * 1000u);
      if (ms % 10 == 0 && ms < command_until_ms) {
        uet_amr::MotionCommand command;
        command.linear_mm_s = linear_mm_s;
        command.angular_mrad_s = angular_mrad_s;
        command.timeout_ms = 100;
        command.flags = uet_amr::command_flag::kEnable;
        link.send(command, at(ms));
      }
      link.poll(at(ms));
    }
  }

  FakeEsp32 esp32;
  Link link;
};

TEST(SerialPort, ExplainsAMissingDevice) {
  uet_amr_hardware::SerialPort port;
  std::string error;
  EXPECT_FALSE(port.open("/dev/does_not_exist", uet_amr::config::kBaudRate, error));
  EXPECT_NE(error.find("does_not_exist"), std::string::npos);
  EXPECT_FALSE(port.is_open());
}

TEST(SerialPort, RejectsAnUnsupportedBaudRate) {
  FakeEsp32 esp32;
  uet_amr_hardware::SerialPort port;
  std::string error;
  EXPECT_FALSE(port.open(esp32.slave_path(), 12345, error));
  EXPECT_NE(error.find("baud"), std::string::npos);
}

TEST(Link, MovesTheBaseAndReportsItBack) {
  Bench bench;
  ASSERT_TRUE(bench.open());

  const int linear_mm_s = 300;
  bench.run(0, 600, linear_mm_s, 0, 600);

  ASSERT_TRUE(bench.link.feedback().has_value());
  const auto& feedback = *bench.link.feedback();
  const double wheel_mrad_s = 1000.0 * (linear_mm_s / 1000.0) / uet_amr::config::kWheelRadiusM;
  EXPECT_NEAR(feedback.left_velocity_mrad_s, wheel_mrad_s, 15.0);
  EXPECT_NEAR(feedback.right_velocity_mrad_s, wheel_mrad_s, 15.0);
  EXPECT_GT(feedback.left_ticks, 20);
  EXPECT_LT(feedback.left_ticks, 35);
  EXPECT_NE(feedback.base_status & uet_amr::base_status::kMotorsEnabled, 0u);

  // No frame was damaged or lost on a clean link.
  EXPECT_EQ(bench.link.stats().crc_errors, 0u);
  EXPECT_EQ(bench.link.stats().seq_lost, 0u);
  EXPECT_GT(bench.link.feedback_count(), 50u);

  // The newest command that has been reported back is a recent one, and the delay is measured.
  EXPECT_GE(bench.link.round_trip_us(), 0);
  EXPECT_LT(bench.link.round_trip_us(), 30000);
  EXPECT_GE(bench.link.frames_sent(), 55u);

  // Telemetry arrives too.
  ASSERT_TRUE(bench.link.telemetry().has_value());
  EXPECT_EQ(bench.link.telemetry()->battery_mv, 36000);
}

TEST(Link, TurnsInPlaceWithOppositeWheels) {
  Bench bench;
  ASSERT_TRUE(bench.open());
  bench.run(0, 600, 0, 1000, 600);  // 1 rad/s counter-clockwise

  const auto& feedback = *bench.link.feedback();
  EXPECT_LT(feedback.left_velocity_mrad_s, -1000);
  EXPECT_GT(feedback.right_velocity_mrad_s, 1000);
  EXPECT_NEAR(feedback.left_velocity_mrad_s, -feedback.right_velocity_mrad_s, 20);
}

TEST(Link, TheBaseStopsWhenCommandsStop) {
  Bench bench;
  ASSERT_TRUE(bench.open());
  bench.run(0, 400, 400, 0, 400);  // drive, then fall silent
  ASSERT_GT(bench.link.feedback()->left_velocity_mrad_s, 3000);

  bench.run(400, 900, 400, 0, 400);  // 500 ms of silence
  const auto& feedback = *bench.link.feedback();
  EXPECT_LT(std::abs(feedback.left_velocity_mrad_s), 50);
  EXPECT_NE(feedback.base_status & uet_amr::base_status::kCommandTimeout, 0u);
  EXPECT_EQ(bench.link.telemetry()->system_status & uet_amr::system_status::kStateMask,
            static_cast<std::uint16_t>(uet_amr::GatewayState::kCommandStale));
}

TEST(Link, NeverAcceptsDamagedData) {
  FakeEsp32::Options noisy;
  noisy.drop = 0.002;
  noisy.corrupt = 0.002;
  Bench bench(noisy);
  ASSERT_TRUE(bench.open());

  // Drive forward for 4 s while checking, at every step, that the encoder never goes backwards.
  std::int32_t previous_ticks = 0;
  bool went_backwards = false;
  for (int ms = 0; ms < 4000; ms += 10) {
    bench.run(ms, ms + 10, 300, 0, 4000);
    if (bench.link.feedback()) {
      if (bench.link.feedback()->left_ticks < previous_ticks) {
        went_backwards = true;
      }
      previous_ticks = bench.link.feedback()->left_ticks;
    }
  }
  EXPECT_FALSE(went_backwards);
  EXPECT_GT(bench.link.stats().crc_errors, 0u);  // the noise was really there
  EXPECT_GT(bench.link.feedback_count(), 250u);  // and most frames still got through
  EXPECT_GT(previous_ticks, 200);                // and the wheels kept counting
}

TEST(Link, ReportsAVanishedDevice) {
  Bench bench;
  ASSERT_TRUE(bench.open());
  bench.run(0, 100, 200, 0, 100);
  EXPECT_TRUE(bench.link.poll(bench.at(100)));

  bench.esp32.unplug();
  EXPECT_FALSE(bench.link.poll(bench.at(110)));
}

TEST(Link, StartsCleanWhenReopened) {
  Bench first;
  ASSERT_TRUE(first.open());
  first.run(0, 200, 300, 0, 200);
  const std::uint32_t epoch = first.link.feedback_epoch();
  EXPECT_GT(first.link.feedback_count(), 0u);

  // A different device (or a rebooted one) on the same Link object.
  FakeEsp32 second_esp32;
  std::string error;
  first.link.close();
  ASSERT_TRUE(first.link.open(second_esp32.slave_path(), uet_amr::config::kBaudRate, error));
  EXPECT_FALSE(first.link.feedback().has_value());
  for (int ms = 0; ms < 100; ++ms) {
    second_esp32.step(static_cast<std::uint32_t>(ms) * 1000u);
    first.link.poll(first.at(500 + ms));
  }
  ASSERT_TRUE(first.link.feedback().has_value());
  EXPECT_NE(first.link.feedback_epoch(), epoch);  // the plugin must not treat this as continuous
}

}  // namespace

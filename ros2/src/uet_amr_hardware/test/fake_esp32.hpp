/**
 * @file fake_esp32.hpp
 * @brief A software stand-in for the ESP32 gateway, on a pseudo-terminal. For the tests only.
 *
 * It speaks the real protocol (the same library as the real firmware will use): it takes motion
 * commands, moves two simulated wheels, and sends feedback at 100 Hz and telemetry at 2 Hz. A
 * command that is not renewed within 100 ms is dropped, like on the real gateway.
 *
 * Time is passed in, so tests can run it faster than real time.
 */

#ifndef UET_AMR_HARDWARE__FAKE_ESP32_HPP_
#define UET_AMR_HARDWARE__FAKE_ESP32_HPP_

#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace uet_amr_hardware {
namespace testing {

/// What the fake gateway gets wrong on purpose.
struct FakeEsp32Options {
  double drop = 0.0;     // chance that a byte on the wire is lost
  double corrupt = 0.0;  // chance that a byte has one bit flipped
  std::uint32_t seed = 1;
  double wheel_time_constant_s = 0.05;
};

class FakeEsp32 {
 public:
  using Options = FakeEsp32Options;

  explicit FakeEsp32(Options options = Options()) : options_(options), rng_(options.seed | 1u) {
    char name[128];
    if (openpty(&master_, &slave_, name, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }
    termios tty{};
    tcgetattr(slave_, &tty);
    cfmakeraw(&tty);
    tcsetattr(slave_, TCSANOW, &tty);
    fcntl(master_, F_SETFL, fcntl(master_, F_GETFL) | O_NONBLOCK);
    slave_path_ = name;
  }

  ~FakeEsp32() {
    unplug();
    if (slave_ >= 0) {
      ::close(slave_);
    }
  }

  FakeEsp32(const FakeEsp32&) = delete;
  FakeEsp32& operator=(const FakeEsp32&) = delete;

  /// The path the other end opens (/dev/pts/N).
  const std::string& slave_path() const {
    return slave_path_;
  }

  /// Simulate pulling the USB cable: the other end sees the device vanish.
  void unplug() {
    if (master_ >= 0) {
      ::close(master_);
      master_ = -1;
    }
  }

  /// Everything the gateway does at this instant (now_us is its own microsecond clock).
  void step(std::uint32_t now_us) {
    if (master_ < 0) {
      return;
    }
    receive(now_us);
    move_wheels(now_us);
    if (!started_) {
      started_ = true;
      next_feedback_us_ = now_us;
      next_telemetry_us_ = now_us;
    }
    if (uet_amr::ts_diff(now_us, next_feedback_us_) >= 0) {
      send_feedback(now_us);
      next_feedback_us_ += 10000;
    }
    if (uet_amr::ts_diff(now_us, next_telemetry_us_) >= 0) {
      send_telemetry(now_us);
      next_telemetry_us_ += 500000;
    }
  }

 private:
  std::int32_t left_ticks() const {
    return ticks(left_angle_);
  }
  std::int32_t right_ticks() const {
    return ticks(right_angle_);
  }

  static std::int32_t ticks(double angle) {
    return static_cast<std::int32_t>(std::lround(angle / uet_amr::robot::kRadPerTick));
  }

  std::uint32_t random() {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 17;
    rng_ ^= rng_ << 5;
    return rng_;
  }

  double unit() {
    return random() / 4294967296.0;
  }

  void receive(std::uint32_t now_us) {
    std::uint8_t buffer[256];
    for (;;) {
      const ssize_t n = ::read(master_, buffer, sizeof(buffer));
      if (n <= 0) {
        break;
      }
      parser_.feed(buffer, static_cast<std::size_t>(n),
                   [this, now_us](const uet_amr::Received& rx) {
                     if (rx.frame.type == uet_amr::Type::kMotionCommand &&
                         rx.seq_event != uet_amr::SeqEvent::kDuplicate &&
                         rx.seq_event != uet_amr::SeqEvent::kReordered) {
                       command_ = uet_amr::MotionCommand::unpack(rx.frame.payload);
                       command_rx_us_ = now_us;
                       have_command_ = true;
                     }
                   });
    }
  }

  void move_wheels(std::uint32_t now_us) {
    const double dt = last_us_valid_ ? uet_amr::ts_diff(now_us, last_us_) / 1e6 : 0.0;
    last_us_ = now_us;
    last_us_valid_ = true;

    // A command stays valid for its own timeout, but never longer than 100 ms.
    const std::uint32_t timeout_ms =
        std::min<std::uint32_t>(command_.timeout_ms == 0 ? 100 : command_.timeout_ms, 100);
    stale_ = !have_command_ || uet_amr::expired(now_us, command_rx_us_, timeout_ms * 1000u);

    double left_target = 0.0, right_target = 0.0;
    enabled_ = !stale_ && (command_.flags & uet_amr::command_flag::kEnable) != 0;
    if (enabled_) {
      uet_amr::robot::to_wheels({command_.linear_mm_s, command_.angular_mrad_s}, left_target,
                                right_target);
    }
    const double blend = 1.0 - std::exp(-dt / options_.wheel_time_constant_s);
    left_speed_ += (left_target - left_speed_) * blend;
    right_speed_ += (right_target - right_speed_) * blend;
    left_angle_ += left_speed_ * dt;
    right_angle_ += right_speed_ * dt;
  }

  void send_feedback(std::uint32_t now_us) {
    uet_amr::FastFeedback f;
    f.left_ticks = left_ticks();
    f.right_ticks = right_ticks();
    f.left_velocity_mrad_s = static_cast<std::int16_t>(std::lround(left_speed_ * 1000.0));
    f.right_velocity_mrad_s = static_cast<std::int16_t>(std::lround(right_speed_ * 1000.0));
    f.base_status = (enabled_ ? uet_amr::base_status::kMotorsEnabled : 0u) |
                    (stale_ ? uet_amr::base_status::kCommandTimeout : 0u) |
                    (static_cast<std::uint32_t>(enabled_ ? uet_amr::ControlState::kRunning
                                                         : uet_amr::ControlState::kSafe)
                     << 8);
    f.applied_cmd_seq = command_.origin_seq;
    const std::uint32_t age_100us = have_command_ ? (now_us - command_rx_us_) / 100u : 0xFFFFu;
    f.cmd_age_100us = static_cast<std::uint16_t>(std::min<std::uint32_t>(age_100us, 0xFFFFu));
    transmit(uet_amr::Type::kFastFeedback, now_us, f.pack());
  }

  void send_telemetry(std::uint32_t now_us) {
    uet_amr::SlowTelemetry t;
    t.battery_mv = 36000;
    t.current_10ma = 120;
    t.temperature_0p1c = 300;
    t.system_status = static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(stale_ ? uet_amr::GatewayState::kCommandStale
                                          : uet_amr::GatewayState::kOk) |
        (stale_ ? 0u : uet_amr::system_status::kJetsonFresh) | uet_amr::system_status::kBaseLinkOk);
    t.fault_flags = stale_ ? uet_amr::fault::kCommandTimeout : 0u;
    transmit(uet_amr::Type::kSlowTelemetry, now_us, t.pack());
  }

  void transmit(uet_amr::Type type, std::uint32_t now_us, const uet_amr::Payload& payload) {
    uet_amr::Frame frame;
    frame.type = type;
    frame.seq = tx_seq_++;
    frame.timestamp_us = now_us;
    frame.payload = payload;
    const uet_amr::Wire wire = uet_amr::encode(frame);

    std::uint8_t out[uet_amr::kFrameSize];
    std::size_t n = 0;
    for (std::uint8_t byte : wire) {
      if (unit() < options_.drop) {
        continue;
      }
      if (unit() < options_.corrupt) {
        byte ^= static_cast<std::uint8_t>(1u << (random() & 7u));
      }
      out[n++] = byte;
    }
    const ssize_t written = ::write(master_, out, n);
    (void)written;  // a full buffer just loses the frame, like a slow real link would
  }

  Options options_;
  std::uint32_t rng_;
  int master_ = -1;
  int slave_ = -1;
  std::string slave_path_;

  uet_amr::Parser parser_;
  uet_amr::MotionCommand command_;
  bool have_command_ = false;
  std::uint32_t command_rx_us_ = 0;
  bool stale_ = true;
  bool enabled_ = false;

  double left_speed_ = 0.0, right_speed_ = 0.0;
  double left_angle_ = 0.0, right_angle_ = 0.0;
  std::uint32_t last_us_ = 0;
  bool last_us_valid_ = false;

  bool started_ = false;
  std::uint32_t next_feedback_us_ = 0;
  std::uint32_t next_telemetry_us_ = 0;
  std::uint16_t tx_seq_ = 0;
};

}  // namespace testing
}  // namespace uet_amr_hardware

#endif  // UET_AMR_HARDWARE__FAKE_ESP32_HPP_

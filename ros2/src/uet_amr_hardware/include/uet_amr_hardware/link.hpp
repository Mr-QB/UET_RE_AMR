/**
 * @file link.hpp
 * @brief The Jetson end of the link to the ESP32: serial port, protocol parser, latest data, stats.
 *
 * No ROS in here, so it can be tested on its own. Time is passed in by the caller.
 */

#ifndef UET_AMR_HARDWARE__LINK_HPP_
#define UET_AMR_HARDWARE__LINK_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "uet_amr_hardware/serial_port.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace uet_amr_hardware {

class Link {
 public:
  using Clock = std::chrono::steady_clock;

  /// @brief Open the port and start with a clean parser. Returns false and explains in error.
  bool open(const std::string& path, int baud, std::string& error);
  void close();
  bool is_open() const {
    return port_.is_open();
  }

  /// @brief Read and parse everything waiting. Returns false if the device is gone.
  bool poll(Clock::time_point now);

  /**
   * @brief Send a command. The frame's sequence number is assigned here; the ESP32 reports it back
   *        in Feedback::command_seq once it has applied the command.
   * @return false if the port is closed or a write failed
   */
  bool send(const uet_amr::Command& command, Clock::time_point now);

  /// Latest feedback, if any has arrived since open().
  const std::optional<uet_amr::Feedback>& feedback() const {
    return feedback_;
  }

  /// Counts every stored feedback; a change means new data.
  std::uint64_t feedback_count() const {
    return feedback_count_;
  }

  /// Changes whenever the sender restarted (or this is the first frame): re-baseline the encoders.
  std::uint32_t feedback_epoch() const {
    return feedback_epoch_;
  }

  Clock::time_point feedback_time() const {
    return feedback_time_;
  }

  const uet_amr::LinkStats& stats() const {
    return parser_.stats();
  }

  std::uint32_t frames_sent() const {
    return frames_sent_;
  }

  /// Time from sending a command until the feedback that first reports it as applied
  /// (microseconds). It includes the wait for the ESP32's next feedback, up to one cycle. Negative
  /// until the first measurement.
  std::int64_t round_trip_us() const {
    return round_trip_us_;
  }

  std::int64_t max_round_trip_us() const {
    return max_round_trip_us_;
  }

 private:
  void handle(const uet_amr::Received& rx, Clock::time_point now);

  struct Sent {
    std::uint16_t seq = 0;
    bool valid = false;
    Clock::time_point time;
  };

  SerialPort port_;
  uet_amr::Parser parser_;
  std::uint16_t tx_seq_ = 0;
  std::uint32_t frames_sent_ = 0;

  std::optional<uet_amr::Feedback> feedback_;
  std::uint64_t feedback_count_ = 0;
  std::uint32_t feedback_epoch_ = 0;
  Clock::time_point feedback_time_{};

  std::array<Sent, 256> sent_{};
  std::uint16_t last_applied_seq_ = 0;
  bool have_applied_ = false;
  std::int64_t round_trip_us_ = -1;
  std::int64_t max_round_trip_us_ = -1;
};

}  // namespace uet_amr_hardware

#endif  // UET_AMR_HARDWARE__LINK_HPP_

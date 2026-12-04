/**
 * @file link.cpp
 * @brief The Jetson end of the link to the ESP32.
 */

#include "uet_amr_hardware/link.hpp"

#include <algorithm>

namespace uet_amr_hardware {

using uet_amr::SeqEvent;

bool Link::open(const std::string& path, int baud, std::string& error) {
  if (!port_.open(path, baud, error)) {
    return false;
  }
  parser_.reset();
  feedback_.reset();
  telemetry_.reset();
  sent_ = {};
  have_applied_ = false;
  round_trip_us_ = -1;
  // tx_seq_ keeps counting: the ESP32 sees one continuous sequence across reconnects of the cable.
  return true;
}

void Link::close() {
  port_.close();
}

bool Link::poll(Clock::time_point now) {
  std::array<std::uint8_t, 512> buffer;
  // A bounded number of reads per call, so a flood of bytes cannot stall the control loop.
  for (int i = 0; i < 8; ++i) {
    const ssize_t n = port_.read(buffer.data(), buffer.size());
    if (n < 0) {
      return false;
    }
    if (n == 0) {
      break;
    }
    parser_.feed(buffer.data(), static_cast<std::size_t>(n),
                 [this, now](const uet_amr::Received& rx) { handle(rx, now); });
  }
  return true;
}

bool Link::send(uet_amr::MotionCommand command, Clock::time_point now) {
  uet_amr::Frame frame;
  frame.type = uet_amr::Type::kMotionCommand;
  frame.seq = tx_seq_++;
  frame.timestamp_us = static_cast<std::uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count());
  command.origin_seq = frame.seq;
  frame.payload = command.pack();

  Sent& slot = sent_[frame.seq & 0xFF];
  slot.seq = frame.seq;
  slot.valid = true;
  slot.time = now;

  const uet_amr::Wire wire = uet_amr::encode(frame);
  if (!port_.write_all(wire.data(), wire.size())) {
    return false;
  }
  ++frames_sent_;
  return true;
}

void Link::handle(const uet_amr::Received& rx, Clock::time_point now) {
  // Late and repeated frames carry old data: they are counted by the parser, and ignored here.
  if (rx.seq_event == SeqEvent::kDuplicate || rx.seq_event == SeqEvent::kReordered) {
    return;
  }

  switch (rx.frame.type) {
    case uet_amr::Type::kFastFeedback: {
      if (rx.seq_event == SeqEvent::kFirst || rx.seq_event == SeqEvent::kPeerReset) {
        ++feedback_epoch_;
      }
      const auto feedback = uet_amr::FastFeedback::unpack(rx.frame.payload);
      feedback_ = feedback;
      feedback_time_ = now;
      ++feedback_count_;

      // The first feedback that reports a command as applied gives the round trip.
      const Sent& slot = sent_[feedback.applied_cmd_seq & 0xFF];
      if (slot.valid && slot.seq == feedback.applied_cmd_seq &&
          (!have_applied_ || feedback.applied_cmd_seq != last_applied_seq_)) {
        const auto total =
            std::chrono::duration_cast<std::chrono::microseconds>(now - slot.time).count();
        round_trip_us_ = std::max<std::int64_t>(0, total - 100LL * feedback.cmd_age_100us);
        max_round_trip_us_ = std::max(max_round_trip_us_, round_trip_us_);
        last_applied_seq_ = feedback.applied_cmd_seq;
        have_applied_ = true;
      }
      break;
    }
    case uet_amr::Type::kSlowTelemetry:
      telemetry_ = uet_amr::SlowTelemetry::unpack(rx.frame.payload);
      telemetry_time_ = now;
      break;
    default:
      break;  // config responses are not used yet; frames for the ESP32 would be a wiring mistake
  }
}

}  // namespace uet_amr_hardware

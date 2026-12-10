/**
 * @file hover_protocol.cpp
 * @brief Hoverboard STM32 USART2 binary protocol encoder and parser.
 */

#include "hover_protocol.hpp"

#include <algorithm>
#include <cstdlib>

#include "uet_amr_protocol/little_endian.hpp"
#include "uet_amr_protocol/sequence.hpp"

namespace uet_amr_fw {

using uet_amr::little_endian::get_i16;
using uet_amr::little_endian::get_u16;
using uet_amr::little_endian::put_i16;
using uet_amr::little_endian::put_u16;

HoverCommandWire encode_hover_command(const HoverCommand& cmd) {
  HoverCommandWire wire{};
  const std::uint16_t checksum = static_cast<std::uint16_t>(
      kHoverStartFrame ^ static_cast<std::uint16_t>(cmd.speed_l) ^
      static_cast<std::uint16_t>(cmd.speed_r) ^ static_cast<std::uint16_t>(cmd.mode));

  put_u16(&wire[0], kHoverStartFrame);
  put_i16(&wire[2], cmd.speed_l);
  put_i16(&wire[4], cmd.speed_r);
  wire[6] = cmd.mode;
  wire[7] = 0;
  put_u16(&wire[8], checksum);
  return wire;
}

void HoverParser::reset() {
  *this = HoverParser();
}

// The number alone cannot tell a long outage from an STM32 restart, so compare it with the time.
void HoverParser::count(std::uint16_t seq, std::uint32_t now_us) {
  last_missed_ = 0;
  if (has_seq_) {
    const std::uint16_t step = static_cast<std::uint16_t>(seq - last_seq_);
    const std::uint32_t expected = (now_us - last_us_) / kHoverFeedbackPeriodUs;
    // Slack for a late loop() and for the two clocks drifting apart.
    const std::uint32_t slack = std::min<std::uint32_t>(50u + expected / 32u, 1000u);
    const bool short_gap = step <= uet_amr::kSeqMaxGap && expected <= uet_amr::kSeqMaxGap;
    const bool matches_time =
        expected + slack > uet_amr::kSeqMaxGap &&
        std::abs(static_cast<std::int16_t>(step - static_cast<std::uint16_t>(expected))) <=
            static_cast<int>(slack);

    // Steps 0 and 1 are a repeat or the next frame, however late it was read.
    if (step > 1) {
      if (short_gap || matches_time) {
        last_missed_ = static_cast<std::uint16_t>(step - 1u);
        dropped_packets_ += last_missed_;
      } else if (seq <= expected + slack) {
        ++restarts_;  // it can only have counted this far since starting again
      }
    }
  }
  has_seq_ = true;
  last_seq_ = seq;
  last_us_ = now_us;
}

bool HoverParser::feed(std::uint8_t byte, std::uint32_t now_us, HoverFeedback& out) {
  const std::uint16_t start_word = static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(byte) << 8) | static_cast<std::uint16_t>(prev_byte_));

  if (idx_ == 0 && start_word == kHoverStartFrame) {
    buf_[0] = prev_byte_;
    buf_[1] = byte;
    idx_ = 2;
  } else if (idx_ >= 2 && idx_ < kHoverFeedbackSize) {
    buf_[idx_++] = byte;
    if (idx_ == kHoverFeedbackSize) {
      idx_ = 0;

      const std::int16_t raw_speed_r = get_i16(&buf_[2]);
      const std::int16_t raw_speed_l = get_i16(&buf_[4]);
      const std::int16_t wheel_r_cnt = get_i16(&buf_[6]);
      const std::int16_t wheel_l_cnt = get_i16(&buf_[8]);
      const std::uint16_t seq = get_u16(&buf_[10]);
      const std::uint16_t rx_checksum = get_u16(&buf_[12]);

      // Match the STM32 firmware: XOR of the start word and all 16-bit fields.
      const std::uint16_t expected_checksum = static_cast<std::uint16_t>(
          kHoverStartFrame ^ static_cast<std::uint16_t>(raw_speed_r) ^
          static_cast<std::uint16_t>(raw_speed_l) ^ static_cast<std::uint16_t>(wheel_r_cnt) ^
          static_cast<std::uint16_t>(wheel_l_cnt) ^ seq);

      if (rx_checksum == expected_checksum) {
        out.speed_r_rpm = raw_speed_r;
        out.speed_l_rpm =
            (raw_speed_l == INT16_MIN) ? INT16_MAX : static_cast<std::int16_t>(-raw_speed_l);
        out.wheel_l_cnt = wheel_l_cnt;
        out.wheel_r_cnt = wheel_r_cnt;
        out.seq = seq;

        count(seq, now_us);
        ++rx_packets_;
        prev_byte_ = 0;
        return true;
      }
    }
  }

  prev_byte_ = byte;
  return false;
}

}  // namespace uet_amr_fw

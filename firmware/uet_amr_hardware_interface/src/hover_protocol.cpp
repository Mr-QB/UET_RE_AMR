/**
 * @file hover_protocol.cpp
 * @brief Hoverboard STM32 USART2 binary protocol encoder and parser.
 */

#include "hover_protocol.hpp"

namespace uet_amr_fw {

namespace {

inline void put_u16(std::uint8_t* out, std::uint16_t v) {
  out[0] = static_cast<std::uint8_t>(v & 0xFFu);
  out[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
}

inline std::uint16_t get_u16(const std::uint8_t* in) {
  return static_cast<std::uint16_t>(static_cast<std::uint16_t>(in[0]) |
                                    (static_cast<std::uint16_t>(in[1]) << 8));
}

}  // namespace

HoverCommandWire encode_hover_command(const HoverCommand& cmd) {
  HoverCommandWire wire{};
  const std::uint16_t checksum = static_cast<std::uint16_t>(
      kHoverStartFrame ^ static_cast<std::uint16_t>(cmd.speed_l) ^
      static_cast<std::uint16_t>(cmd.speed_r) ^ static_cast<std::uint16_t>(cmd.mode));

  put_u16(&wire[0], kHoverStartFrame);
  put_u16(&wire[2], static_cast<std::uint16_t>(cmd.speed_l));
  put_u16(&wire[4], static_cast<std::uint16_t>(cmd.speed_r));
  wire[6] = cmd.mode;
  wire[7] = 0;
  put_u16(&wire[8], checksum);
  return wire;
}

void HoverParser::reset() {
  *this = HoverParser();
}

bool HoverParser::feed(std::uint8_t byte, HoverFeedback& out) {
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

      const std::int8_t raw_speed_r = static_cast<std::int8_t>(buf_[2]);
      const std::int8_t raw_speed_l = static_cast<std::int8_t>(buf_[3]);
      const std::int16_t wheel_r_cnt = static_cast<std::int16_t>(get_u16(&buf_[4]));
      const std::int16_t wheel_l_cnt = static_cast<std::int16_t>(get_u16(&buf_[6]));
      const std::uint16_t seq = get_u16(&buf_[8]);
      const std::uint16_t rx_checksum = get_u16(&buf_[10]);

      // Match STM32 firmware XOR over sign-extended int16 speeds and 16-bit counters.
      const std::uint16_t expected_checksum = static_cast<std::uint16_t>(
          kHoverStartFrame ^ static_cast<std::uint16_t>(static_cast<std::int16_t>(raw_speed_r)) ^
          static_cast<std::uint16_t>(static_cast<std::int16_t>(raw_speed_l)) ^
          static_cast<std::uint16_t>(wheel_r_cnt) ^ static_cast<std::uint16_t>(wheel_l_cnt) ^ seq);

      if (rx_checksum == expected_checksum) {
        out.speed_r_rpm = raw_speed_r;
        out.speed_l_rpm = (raw_speed_l == -128) ? 127 : static_cast<std::int8_t>(-raw_speed_l);
        out.wheel_l_cnt = wheel_l_cnt;
        out.wheel_r_cnt = wheel_r_cnt;
        out.seq = seq;

        if (has_seq_) {
          const std::uint16_t expected_seq = static_cast<std::uint16_t>(last_seq_ + 1u);
          last_missed_ = static_cast<std::uint16_t>(seq - expected_seq);
          dropped_packets_ += last_missed_;
        } else {
          has_seq_ = true;
          last_missed_ = 0;
        }
        last_seq_ = seq;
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

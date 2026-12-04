/**
 * @file test_frame.cpp
 * @brief CRC-16, frame encode/decode, and the exhaustive 1-3 bit error test.
 */

#include <cstring>

#include "test_util.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace {

// A bit-by-bit CRC written from the definition, independent of the library's table.
std::uint16_t reference_crc16(const std::uint8_t* data, std::size_t length) {
  std::uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < length; ++i) {
    crc = static_cast<std::uint16_t>(crc ^ (static_cast<std::uint16_t>(data[i]) << 8));
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021u)
                            : static_cast<std::uint16_t>(crc << 1);
    }
  }
  return crc;
}

uet_amr::Frame sample_frame(uet_amr::Type type, std::uint16_t seq, std::uint32_t timestamp,
                            std::uint8_t fill) {
  uet_amr::Frame f;
  f.type = type;
  f.seq = seq;
  f.timestamp_us = timestamp;
  for (std::size_t i = 0; i < f.payload.size(); ++i) {
    f.payload[i] = static_cast<std::uint8_t>(fill + i);
  }
  return f;
}

}  // namespace

void test_crc_and_frame() {
  const std::uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  Rng rng{12345u};

  // The published check value of CRC-16/CCITT-FALSE, and the empty input.
  CHECK_EQ(uet_amr::crc16(check, 9), 0x29B1);
  CHECK_EQ(uet_amr::crc16(check, 0), 0xFFFF);

  // The table matches a bit-by-bit computation on random data of many lengths.
  std::uint8_t buffer[64];
  for (int n = 0; n < 2000; ++n) {
    const std::size_t length = rng.next() % sizeof(buffer);
    for (std::size_t i = 0; i < length; ++i)
      buffer[i] = static_cast<std::uint8_t>(rng.next());
    CHECK_EQ(uet_amr::crc16(buffer, length), reference_crc16(buffer, length));
  }

  // Encode, check the fixed parts of the layout, decode back.
  uet_amr::Frame in = sample_frame(uet_amr::Type::kFastFeedback, 0xABCD, 0x01020304u, 0x10);
  uet_amr::Wire wire = uet_amr::encode(in);
  CHECK_EQ(wire[0], 0xA5);
  CHECK_EQ(wire[1], 0x5A);
  CHECK_EQ(wire[2], uet_amr::kProtocolVersion);
  CHECK_EQ(wire[3], 0x81);
  CHECK_EQ(wire[4], 0xCD);  // seq, little-endian
  CHECK_EQ(wire[5], 0xAB);
  CHECK_EQ(wire[6], 0x04);  // timestamp, little-endian
  CHECK_EQ(wire[7], 0x03);
  CHECK_EQ(wire[8], 0x02);
  CHECK_EQ(wire[9], 0x01);
  CHECK_EQ(wire[10], 0x10);  // payload starts here
  CHECK_EQ(wire[29], 0x10 + 19);
  CHECK_EQ((static_cast<unsigned>(wire[31]) << 8) | wire[30], uet_amr::crc16(wire.data(), 30));

  uet_amr::Frame out;
  CHECK(uet_amr::decode(wire, out) == uet_amr::Status::kOk);
  CHECK(out.type == in.type);
  CHECK_EQ(out.seq, in.seq);
  CHECK_EQ(out.timestamp_us, in.timestamp_us);
  CHECK(out.payload == in.payload);

  // Wrong sync.
  wire = uet_amr::encode(in);
  wire[0] ^= 0xFF;
  CHECK(uet_amr::decode(wire, out) == uet_amr::Status::kBadSync);

  // A bad CRC is reported as a CRC error, even when the version byte is also wrong.
  wire = uet_amr::encode(in);
  wire[2] = 9;
  CHECK(uet_amr::decode(wire, out) == uet_amr::Status::kBadCrc);

  // An intact frame from a different protocol version, and one with an unknown type.
  wire = uet_amr::encode(in);
  wire[2] = 2;
  const std::uint16_t crc = uet_amr::crc16(wire.data(), 30);
  wire[30] = static_cast<std::uint8_t>(crc & 0xFF);
  wire[31] = static_cast<std::uint8_t>(crc >> 8);
  CHECK(uet_amr::decode(wire, out) == uet_amr::Status::kBadVersion);

  in.type = static_cast<uet_amr::Type>(0x55);
  wire = uet_amr::encode(in);
  CHECK(uet_amr::decode(wire, out) == uet_amr::Status::kBadType);

  // The type table, and the direction bit.
  CHECK(uet_amr::is_known_type(0x01));
  CHECK(uet_amr::is_known_type(0x02));
  CHECK(uet_amr::is_known_type(0x81));
  CHECK(uet_amr::is_known_type(0x82));
  CHECK(uet_amr::is_known_type(0x83));
  CHECK(!uet_amr::is_known_type(0x00));
  CHECK(!uet_amr::is_known_type(0x03));
  CHECK(!uet_amr::is_known_type(0x84));
  CHECK(!uet_amr::towards_jetson(uet_amr::Type::kMotionCommand));
  CHECK(uet_amr::towards_jetson(uet_amr::Type::kFastFeedback));
}

// CRC-16/CCITT-FALSE has Hamming distance 4 at this length: EVERY error of 1, 2 or 3 flipped bits
// must be caught. Prove it by trying all of them on three different frames (about 2.8 million
// variants each).
void test_bit_flips() {
  const uet_amr::Frame frames[3] = {
      sample_frame(uet_amr::Type::kMotionCommand, 1, 1000, 0x00),
      sample_frame(uet_amr::Type::kFastFeedback, 0xFFFF, 0xFFFFFFFFu, 0xFF),
      sample_frame(uet_amr::Type::kConfigResponse, 31337, 0x5A5A5A5Au, 0xA5),
  };
  unsigned long undetected = 0;
  uet_amr::Frame out;

  for (const uet_amr::Frame& frame : frames) {
    const uet_amr::Wire good = uet_amr::encode(frame);
    CHECK(uet_amr::decode(good, out) == uet_amr::Status::kOk);

    for (unsigned a = 0; a < 256; ++a) {
      uet_amr::Wire one = good;
      one[a >> 3] ^= static_cast<std::uint8_t>(1u << (a & 7));
      if (uet_amr::decode(one, out) == uet_amr::Status::kOk)
        ++undetected;

      for (unsigned b = a + 1; b < 256; ++b) {
        uet_amr::Wire two = one;
        two[b >> 3] ^= static_cast<std::uint8_t>(1u << (b & 7));
        if (uet_amr::decode(two, out) == uet_amr::Status::kOk)
          ++undetected;

        for (unsigned c = b + 1; c < 256; ++c) {
          two[c >> 3] ^= static_cast<std::uint8_t>(1u << (c & 7));
          if (uet_amr::decode(two, out) == uet_amr::Status::kOk)
            ++undetected;
          two[c >> 3] ^= static_cast<std::uint8_t>(1u << (c & 7));
        }
      }
    }
  }
  CHECK_EQ(undetected, 0);
}

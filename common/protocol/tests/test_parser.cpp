/**
 * @file test_parser.cpp
 * @brief Stream parser tests: splitting, recovery from damage, and noise.
 */

#include <cstring>
#include <vector>

#include "test_util.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace {

using Bytes = std::vector<std::uint8_t>;

uet_amr::Wire make_frame(uet_amr::Type type, std::uint16_t seq, std::uint32_t timestamp,
                         std::uint8_t fill) {
  uet_amr::Frame f;
  f.type = type;
  f.seq = seq;
  f.timestamp_us = timestamp;
  for (std::size_t i = 0; i < f.payload.size(); ++i) {
    f.payload[i] = static_cast<std::uint8_t>(fill + 3 * i);
  }
  return uet_amr::encode(f);
}

void append(Bytes& bytes, const uet_amr::Wire& wire, std::size_t from = 0,
            std::size_t count = uet_amr::kFrameSize) {
  bytes.insert(bytes.end(), wire.begin() + static_cast<std::ptrdiff_t>(from),
               wire.begin() + static_cast<std::ptrdiff_t>(from + count));
}

std::vector<uet_amr::Received> feed_all(uet_amr::Parser& parser, const Bytes& bytes) {
  std::vector<uet_amr::Received> got;
  parser.feed(bytes.data(), bytes.size(),
              [&got](const uet_amr::Received& rx) { got.push_back(rx); });
  return got;
}

}  // namespace

// Reading a serial port gives arbitrary pieces of the stream. Cut two frames at every possible
// place.
void test_parser_stream() {
  Bytes stream;
  append(stream, make_frame(uet_amr::Type::kMotionCommand, 10, 100, 0x11));
  append(stream, make_frame(uet_amr::Type::kFastFeedback, 11, 200, 0x22));

  for (std::size_t split = 0; split <= stream.size(); ++split) {
    uet_amr::Parser parser;
    std::vector<uet_amr::Received> got;
    auto collect = [&got](const uet_amr::Received& rx) { got.push_back(rx); };
    parser.feed(stream.data(), split, collect);
    parser.feed(stream.data() + split, stream.size() - split, collect);

    CHECK_EQ(got.size(), 2);
    if (got.size() != 2)
      continue;
    CHECK_EQ(got[0].frame.seq, 10);
    CHECK_EQ(got[0].frame.timestamp_us, 100);
    CHECK_EQ(got[1].frame.seq, 11);
    CHECK(got[1].frame.type == uet_amr::Type::kFastFeedback);
    CHECK(got[1].seq_event == uet_amr::SeqEvent::kInOrder);
    CHECK_EQ(parser.stats().frames_valid, 2);
    CHECK_EQ(parser.stats().bytes_discarded, 0);
  }

  // Many frames in one read, and one byte at a time.
  Bytes many;
  for (std::uint16_t i = 0; i < 10; ++i) {
    append(many, make_frame(uet_amr::Type::kSlowTelemetry, i, 0, static_cast<std::uint8_t>(i)));
  }
  uet_amr::Parser all_at_once;
  const auto got = feed_all(all_at_once, many);
  CHECK_EQ(got.size(), 10);
  CHECK_EQ(got.back().frame.seq, 9);

  uet_amr::Parser byte_by_byte;
  std::size_t delivered = 0;
  for (std::uint8_t byte : many) {
    delivered += byte_by_byte.feed(&byte, 1, [](const uet_amr::Received&) {});
  }
  CHECK_EQ(delivered, 10);
}

// Damage must cost only the damaged frame, never the ones around it.
void test_parser_recovery() {
  const uet_amr::Wire a = make_frame(uet_amr::Type::kMotionCommand, 1, 10, 0x01);
  const uet_amr::Wire b = make_frame(uet_amr::Type::kMotionCommand, 2, 20, 0x02);
  const uet_amr::Wire c = make_frame(uet_amr::Type::kMotionCommand, 3, 30, 0x03);

  {  // Garbage before, between and after the frames.
    uet_amr::Parser parser;
    Bytes stream = {0x00, 0xA5, 0x11};  // a lone A5 that is not a sync word
    append(stream, a);
    for (std::uint8_t junk : {0xFF, 0xA5, 0xA5})
      stream.push_back(junk);
    append(stream, b);
    const auto got = feed_all(parser, stream);
    CHECK_EQ(got.size(), 2);
    if (got.size() == 2) {
      CHECK_EQ(got[0].frame.seq, 1);
      CHECK_EQ(got[1].frame.seq, 2);
    }
    CHECK_EQ(parser.stats().crc_errors, 0);
    CHECK_EQ(parser.stats().bytes_discarded, 6);
  }
  {  // A frame with one byte lost in the middle (31 bytes) swallows the start of the next frame,
     // but the next frame is still found inside the rejected bytes.
    uet_amr::Parser parser;
    Bytes stream;
    append(stream, a, 0, 15);
    append(stream, a, 16, uet_amr::kFrameSize - 16);  // byte 15 dropped
    append(stream, b);
    append(stream, c);
    const auto got = feed_all(parser, stream);
    CHECK_EQ(got.size(), 2);
    if (got.size() == 2) {
      CHECK_EQ(got[0].frame.seq, 2);
      CHECK_EQ(got[1].frame.seq, 3);
      CHECK(got[1].seq_event == uet_amr::SeqEvent::kInOrder);
    }
    CHECK_EQ(parser.stats().crc_errors, 1);
  }
  {  // A frame cut off after 10 bytes, followed by a complete one: the complete one starts INSIDE
     // the candidate the parser is still collecting, so recovery must rescan the buffer, not drop
     // it.
    uet_amr::Parser parser;
    Bytes stream;
    append(stream, a, 0, 10);
    append(stream, b);
    const auto got = feed_all(parser, stream);
    CHECK_EQ(got.size(), 1);
    if (got.size() == 1)
      CHECK_EQ(got[0].frame.seq, 2);
    CHECK_EQ(parser.stats().crc_errors, 1);
  }
  {  // A payload that is full of sync words must not confuse a good frame.
    uet_amr::Frame f;
    f.type = uet_amr::Type::kFastFeedback;
    f.seq = 77;
    f.timestamp_us = 0x5AA5A55Au;
    for (std::size_t i = 0; i < f.payload.size(); ++i) {
      f.payload[i] = (i & 1) ? uet_amr::kSyncHi : uet_amr::kSyncLo;
    }
    uet_amr::Parser parser;
    Bytes stream;
    append(stream, uet_amr::encode(f));
    const auto got = feed_all(parser, stream);
    CHECK_EQ(got.size(), 1);
    if (got.size() == 1)
      CHECK(got[0].frame.payload == f.payload);
  }
  {  // An intact frame of another version is counted as invalid, not as corrupt.
    uet_amr::Wire wire = make_frame(uet_amr::Type::kMotionCommand, 5, 5, 0);
    wire[2] = 7;
    const std::uint16_t crc = uet_amr::crc16(wire.data(), 30);
    wire[30] = static_cast<std::uint8_t>(crc & 0xFF);
    wire[31] = static_cast<std::uint8_t>(crc >> 8);

    uet_amr::Parser parser;
    Bytes stream;
    append(stream, wire);
    CHECK_EQ(feed_all(parser, stream).size(), 0);
    CHECK_EQ(parser.stats().invalid_frames, 1);
    CHECK_EQ(parser.stats().crc_errors, 0);
    CHECK_EQ(parser.stats().frames_total, 1);
  }
}

// Random bytes must never be accepted as a frame, and must not wedge the parser.
void test_parser_noise() {
  Rng rng{2024u};
  uet_amr::Parser parser;
  uet_amr::Received rx;
  long accepted = 0;

  for (long i = 0; i < 20000000L; ++i) {
    if (parser.feed(static_cast<std::uint8_t>(rng.next()), rx))
      ++accepted;
  }
  CHECK_EQ(accepted, 0);

  // Noise densely seeded with sync words (the worst case for false starts), then a good frame.
  for (long i = 0; i < 2000000L; ++i) {
    const std::uint32_t r = rng.next();
    const std::uint8_t byte = (r & 3u) == 0   ? uet_amr::kSyncLo
                              : (r & 3u) == 1 ? uet_amr::kSyncHi
                                              : static_cast<std::uint8_t>(r >> 8);
    if (parser.feed(byte, rx))
      ++accepted;
  }
  CHECK_EQ(accepted, 0);

  Bytes stream;
  append(stream, make_frame(uet_amr::Type::kSlowTelemetry, 1234, 99, 0x42));
  const auto got = feed_all(parser, stream);
  CHECK_EQ(got.size(), 1);
  if (got.size() == 1)
    CHECK_EQ(got[0].frame.seq, 1234);
}

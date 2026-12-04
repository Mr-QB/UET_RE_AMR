/**
 * @file test_soak.cpp
 * @brief Long two-way soak test over a noisy wire.
 *
 * Two parsers talk to each other in both directions at once. The wire drops bytes, flips bits and
 * injects junk. Whatever the damage, a frame the parser hands over must be exactly one that was
 * sent.
 */

#include <cstring>
#include <vector>

#include "test_util.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace {

constexpr int kFramesPerDirection = 200000;
constexpr std::size_t kSeqSpace = 65536;

struct Direction {
  Rng rng{};
  std::uint16_t next_seq = 0;
  std::uint32_t next_timestamp = 0;
  std::vector<uet_amr::Frame> sent =
      std::vector<uet_amr::Frame>(kSeqSpace);  // newest frame per seq
  uet_amr::Parser parser;
  long frames_sent = 0;
  long delivered = 0;
  long corrupt_accepted = 0;
};

const uet_amr::Type kTypes[5] = {uet_amr::Type::kMotionCommand, uet_amr::Type::kConfigCommand,
                                 uet_amr::Type::kFastFeedback, uet_amr::Type::kSlowTelemetry,
                                 uet_amr::Type::kConfigResponse};

// Send one frame through the noisy wire of this direction, delivered in random-sized chunks.
void send_one(Direction& d, double drop, double flip, double inject) {
  uet_amr::Frame f;
  f.type = kTypes[d.rng.next() % 5];
  f.seq = d.next_seq++;
  d.next_timestamp += 5000u + (d.rng.next() % 10000u);
  f.timestamp_us = d.next_timestamp;
  for (auto& byte : f.payload)
    byte = static_cast<std::uint8_t>(d.rng.next());
  d.sent[f.seq] = f;
  ++d.frames_sent;

  std::vector<std::uint8_t> wire;
  for (std::uint8_t b : uet_amr::encode(f)) {
    if (d.rng.unit() < inject)
      wire.push_back(static_cast<std::uint8_t>(d.rng.next()));
    if (d.rng.unit() < drop)
      continue;
    if (d.rng.unit() < flip)
      b ^= static_cast<std::uint8_t>(1u << (d.rng.next() & 7u));
    wire.push_back(b);
  }

  auto on_frame = [&d](const uet_amr::Received& rx) {
    const uet_amr::Frame& want = d.sent[rx.frame.seq];
    ++d.delivered;
    if (want.type != rx.frame.type || want.timestamp_us != rx.frame.timestamp_us ||
        want.payload != rx.frame.payload) {
      ++d.corrupt_accepted;
    }
  };
  for (std::size_t offset = 0; offset < wire.size();) {
    const std::size_t chunk = std::min<std::size_t>(1 + d.rng.next() % 40, wire.size() - offset);
    d.parser.feed(wire.data() + offset, chunk, on_frame);
    offset += chunk;
  }
}

}  // namespace

void test_soak_bidirectional() {
  Direction dir[2];
  dir[0].rng.state = 7777u;
  dir[1].rng.state = 7777u + 1013u;
  dir[1].next_seq = 60000;              // the second direction starts near the sequence wrap
  dir[1].next_timestamp = 4290000000u;  // and near the clock wrap

  // Interleaved, like a full-duplex link. Error rates are far worse than a real cable.
  for (int i = 0; i < kFramesPerDirection; ++i) {
    send_one(dir[0], 0.0005, 0.001, 0.0002);
    send_one(dir[1], 0.0005, 0.001, 0.0002);
  }

  for (int k = 0; k < 2; ++k) {
    const uet_amr::LinkStats& s = dir[k].parser.stats();
    const long damaged = dir[k].frames_sent - dir[k].delivered;

    // The one that matters: nothing corrupted was ever accepted.
    CHECK_EQ(dir[k].corrupt_accepted, 0);

    // The parser's books agree with what was really delivered and what was really lost.
    CHECK_EQ(s.frames_valid, dir[k].delivered);
    CHECK_EQ(s.frames_total, s.frames_valid + s.crc_errors + s.invalid_frames);
    CHECK(damaged > 0);  // the noise really did hit
    CHECK(s.crc_errors > 0);
    CHECK(static_cast<long>(s.seq_lost) <= damaged);
    CHECK(static_cast<long>(s.seq_lost) >=
          damaged * 8 / 10);     // nearly every loss shows up as a gap
    CHECK_EQ(s.peer_resets, 0);  // damage is never mistaken for a restart
    CHECK(dir[k].delivered > kFramesPerDirection * 9 / 10);

    std::printf("     direction %d: sent %ld, delivered %ld, crc %u, lost %u, discarded %u bytes\n",
                k, dir[k].frames_sent, dir[k].delivered, s.crc_errors, s.seq_lost,
                s.bytes_discarded);
  }
}

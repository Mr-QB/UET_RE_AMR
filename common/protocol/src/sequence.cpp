/**
 * @file sequence.cpp
 * @brief Sequence-number tracking.
 */

#include "uet_amr_protocol/sequence.hpp"

namespace uet_amr {

SeqResult SeqTracker::track(std::uint16_t seq, LinkStats* stats) {
  if (!valid_) {
    valid_ = true;
    last_ = seq;
    return {SeqEvent::kFirst, 0};
  }

  // Distance from the previous frame as a signed number: modular, so 65535 -> 0 is a step of +1.
  const auto step = static_cast<std::uint16_t>(seq - last_);
  const int delta = step <= 0x7FFF ? static_cast<int>(step) : static_cast<int>(step) - 0x10000;

  if (delta == 1) {
    last_ = seq;
    return {SeqEvent::kInOrder, 0};
  }
  if (delta == 0) {
    if (stats) {
      ++stats->duplicates;
    }
    return {SeqEvent::kDuplicate, 0};
  }
  if (delta > 1 && delta <= kSeqMaxGap) {
    const auto lost = static_cast<std::uint16_t>(delta - 1);
    if (stats) {
      ++stats->seq_gap_events;
      stats->seq_lost += lost;
    }
    last_ = seq;
    return {SeqEvent::kGap, lost};
  }
  if (delta < 0 && delta >= -kSeqReorderWindow) {
    if (stats) {
      ++stats->reordered;
    }
    return {SeqEvent::kReordered, 0};  // keep last_: the stream is still ahead of this frame
  }

  // Too far in either direction to be loss or reordering: the sender restarted its counter.
  if (stats) {
    ++stats->peer_resets;
  }
  last_ = seq;
  return {SeqEvent::kPeerReset, 0};
}

}  // namespace uet_amr

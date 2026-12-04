/**
 * @file sequence.hpp
 * @brief Link statistics, and detection of lost, repeated and reordered packets by sequence number.
 */

#ifndef UET_AMR_PROTOCOL__SEQUENCE_HPP_
#define UET_AMR_PROTOCOL__SEQUENCE_HPP_

#include <cstdint>

namespace uet_amr {

struct LinkStats {
  std::uint32_t frames_total = 0;     // 32-byte candidates that started with a sync word
  std::uint32_t frames_valid = 0;     // of those: passed every check
  std::uint32_t crc_errors = 0;       // corrupted (or a false sync in noise)
  std::uint32_t invalid_frames = 0;   // CRC fine, but unknown version or packet type
  std::uint32_t bytes_discarded = 0;  // bytes skipped while looking for a sync word
  std::uint32_t seq_lost = 0;         // frames missing, summed over all gaps
  std::uint32_t seq_gap_events = 0;   // number of separate gaps
  std::uint32_t duplicates = 0;       // same sequence number twice in a row
  std::uint32_t reordered = 0;        // an older sequence number after a newer one
  std::uint32_t peer_resets = 0;      // the sender restarted its counter
  std::uint32_t timeouts = 0;         // communication timeouts; counted by the application
};

enum class SeqEvent {
  kFirst,  // first frame seen
  kInOrder,
  kGap,  // frames were lost before this one
  kDuplicate,
  kReordered,
  kPeerReset,
};

/// A jump forward by more than this is a restarted sender, not loss.
inline constexpr int kSeqMaxGap = 1000;

/// A step back by up to this much is reordering, more is a restart.
inline constexpr int kSeqReorderWindow = 64;

struct SeqResult {
  SeqEvent event;
  std::uint16_t lost;  // frames missing before this one (non-zero only for kGap)
};

/// @brief Detects lost, duplicated and reordered frames from their sequence numbers.
class SeqTracker {
 public:
  /// @brief Classify seq against the previous one (modular arithmetic) and update stats, if given.
  SeqResult track(std::uint16_t seq, LinkStats* stats = nullptr);

 private:
  std::uint16_t last_ = 0;
  bool valid_ = false;
};

}  // namespace uet_amr

#endif  // UET_AMR_PROTOCOL__SEQUENCE_HPP_

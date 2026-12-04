/**
 * @file parser.cpp
 * @brief The stream parser: sync search, frame check, and recovery after damage.
 */

#include "uet_amr_protocol/parser.hpp"

#include <algorithm>

namespace uet_amr {

// The buffer holds a candidate that failed a check. Throw away everything up to the next place that
// could start a frame and keep the rest: a real frame may begin inside the bytes we just rejected,
// and dropping the whole 32 bytes would lose it.
void Parser::resync() {
  std::size_t i = 1;
  for (; i < length_; ++i) {
    if (buffer_[i] != kSyncLo) {
      continue;
    }
    // A sync word, or a lone A5 at the very end that the next byte may complete.
    if (i + 1 >= length_ || buffer_[i + 1] == kSyncHi) {
      break;
    }
  }
  stats_.bytes_discarded += static_cast<std::uint32_t>(i);
  length_ -= i;
  std::copy(buffer_.begin() + static_cast<std::ptrdiff_t>(i),
            buffer_.begin() + static_cast<std::ptrdiff_t>(i + length_), buffer_.begin());
}

bool Parser::candidate_complete(Received& rx) {
  ++stats_.frames_total;

  switch (decode(buffer_, rx.frame)) {
    case Status::kOk: {
      ++stats_.frames_valid;
      const SeqResult seq = seq_.track(rx.frame.seq, &stats_);
      rx.seq_event = seq.event;
      rx.lost = seq.lost;
      length_ = 0;
      return true;
    }
    case Status::kBadVersion:
    case Status::kBadType:
      ++stats_.invalid_frames;
      break;
    case Status::kBadCrc:
    case Status::kBadSync:  // cannot happen: the buffer always starts with a sync word
    default:
      ++stats_.crc_errors;
      break;
  }
  resync();
  return false;
}

bool Parser::feed(std::uint8_t byte, Received& rx) {
  if (length_ == 0) {
    if (byte == kSyncLo) {
      buffer_[length_++] = byte;
    } else {
      ++stats_.bytes_discarded;
    }
    return false;
  }

  if (length_ == 1 && byte != kSyncHi) {
    // The A5 we kept was not a sync word after all. This byte may start a new one.
    ++stats_.bytes_discarded;
    length_ = 0;
    if (byte == kSyncLo) {
      buffer_[length_++] = byte;
    } else {
      ++stats_.bytes_discarded;
    }
    return false;
  }

  buffer_[length_++] = byte;
  if (length_ < kFrameSize) {
    return false;
  }
  return candidate_complete(rx);
}

}  // namespace uet_amr

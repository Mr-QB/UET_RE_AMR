/**
 * @file timestamp.cpp
 * @brief Extending 32-bit timestamps to 64 bits.
 */

#include "uet_amr_protocol/timestamp.hpp"

namespace uet_amr {

static_assert(ts_diff(5, 0xFFFFFFFBu) == 10, "timestamp difference across the wrap");

std::uint64_t TimestampUnwrapper::unwrap(std::uint32_t timestamp) {
  if (!valid_) {
    // Start one full wrap above zero so a slightly older second stamp cannot underflow.
    valid_ = true;
    value_ = static_cast<std::uint64_t>(timestamp) + 0x100000000ull;
    return value_;
  }
  value_ = static_cast<std::uint64_t>(static_cast<std::int64_t>(value_) +
                                      ts_diff(timestamp, static_cast<std::uint32_t>(value_)));
  return value_;
}

}  // namespace uet_amr

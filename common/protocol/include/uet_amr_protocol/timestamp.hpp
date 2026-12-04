/**
 * @file timestamp.hpp
 * @brief Helpers for the 32-bit microsecond timestamps and for timeouts on the local clock.
 *
 * Timestamps are uint32 microseconds from the sender's monotonic clock and wrap after 71.58
 * minutes. Freshness must be judged on the LOCAL clock: never compare a remote timestamp with a
 * local one.
 */

#ifndef UET_AMR_PROTOCOL__TIMESTAMP_HPP_
#define UET_AMR_PROTOCOL__TIMESTAMP_HPP_

#include <cstdint>

namespace uet_amr {

/// @brief a - b as a signed number, correct across the wrap while |a - b| < 2^31 (35.8 minutes).
constexpr std::int32_t ts_diff(std::uint32_t a, std::uint32_t b) {
  const std::uint32_t d = a - b;  // unsigned arithmetic wraps by definition
  return d <= 0x7FFFFFFFu ? static_cast<std::int32_t>(d)
                          : static_cast<std::int32_t>(-static_cast<std::int64_t>(~d) - 1);
}

/**
 * @brief Extends a stream of 32-bit timestamps to 64 bits that keep growing across wraps.
 * @note Call it for every frame, in arrival order.
 */
class TimestampUnwrapper {
 public:
  std::uint64_t unwrap(std::uint32_t timestamp);

 private:
  std::uint64_t value_ = 0;
  bool valid_ = false;
};

/// @brief Time between two readings of the same local clock (any unit), wrap-safe.
constexpr std::uint32_t elapsed(std::uint32_t now, std::uint32_t then) {
  return now - then;
}

/// @brief True when more than timeout has passed since last.
constexpr bool expired(std::uint32_t now, std::uint32_t last, std::uint32_t timeout) {
  return elapsed(now, last) > timeout;
}

}  // namespace uet_amr

#endif  // UET_AMR_PROTOCOL__TIMESTAMP_HPP_

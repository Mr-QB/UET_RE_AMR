/**
 * @file test_timestamp.cpp
 * @brief Timestamp differences and unwrapping across the 32-bit wrap, and timeouts.
 */

#include "test_util.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

void test_time_helpers() {
  // Differences across the wrap of the 32-bit microsecond counter.
  CHECK_EQ(uet_amr::ts_diff(10, 5), 5);
  CHECK_EQ(uet_amr::ts_diff(5, 10), -5);
  CHECK_EQ(uet_amr::ts_diff(5, 0xFFFFFFFBu), 10);  // 5 is 10 us after 0xFFFFFFFB
  CHECK_EQ(uet_amr::ts_diff(0xFFFFFFFBu, 5), -10);
  CHECK_EQ(uet_amr::ts_diff(0x7FFFFFFFu, 0), 2147483647);
  CHECK_EQ(uet_amr::ts_diff(0x80000000u, 0), -2147483647LL - 1);

  {  // Unwrapping keeps growing across wraps and tolerates a slightly older sample.
    uet_amr::TimestampUnwrapper u;
    const std::uint64_t a = u.unwrap(0xFFFFFF00u);
    const std::uint64_t b = u.unwrap(0x00000100u);  // wrapped
    const std::uint64_t c = u.unwrap(0xFFFFFFF0u);  // a stale one from before the wrap
    const std::uint64_t d = u.unwrap(0x00001000u);
    CHECK_EQ(b - a, 0x200);
    CHECK_EQ(b - c, 0x110);
    CHECK(d > b);
    CHECK_EQ(d - b, 0x1000 - 0x100);
  }
  {  // 3 hours at 100 Hz: always increasing by exactly the step.
    uet_amr::TimestampUnwrapper u;
    std::uint32_t ts = 4000000000u;
    std::uint64_t previous = u.unwrap(ts);
    bool ok = true;
    for (long i = 0; i < 3L * 3600 * 100; ++i) {
      ts += 10000u;  // 10 ms
      const std::uint64_t now = u.unwrap(ts);
      if (now - previous != 10000u)
        ok = false;
      previous = now;
    }
    CHECK(ok);
  }

  // Timeouts on the local clock, including across its wrap.
  CHECK_EQ(uet_amr::elapsed(1000, 400), 600);
  CHECK_EQ(uet_amr::elapsed(50, 0xFFFFFFF6u), 60);
  CHECK(!uet_amr::expired(1100, 1000, 100));  // exactly at the timeout: not yet
  CHECK(uet_amr::expired(1101, 1000, 100));
  CHECK(uet_amr::expired(30, 0xFFFFFFF0u, 40));  // 46 elapsed across the wrap
  CHECK(!uet_amr::expired(30, 0xFFFFFFF0u, 46));
}

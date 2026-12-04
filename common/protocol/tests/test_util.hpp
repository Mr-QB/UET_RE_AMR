/**
 * @file test_util.hpp
 * @brief A tiny test harness (CHECK macros, deterministic random numbers). No dependencies.
 */

#pragma once

#include <cstdint>
#include <cstdio>

extern int g_checks;
extern int g_failures;

#define CHECK(condition)                                                          \
  do {                                                                            \
    ++g_checks;                                                                   \
    if (!(condition)) {                                                           \
      ++g_failures;                                                               \
      std::fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
    }                                                                             \
  } while (0)

// Compare as 64-bit numbers and print both values on failure.
#define CHECK_EQ(actual, expected)                                                          \
  do {                                                                                      \
    const long long a_ = static_cast<long long>(actual);                                    \
    const long long e_ = static_cast<long long>(expected);                                  \
    ++g_checks;                                                                             \
    if (a_ != e_) {                                                                         \
      ++g_failures;                                                                         \
      std::fprintf(stderr, "  FAIL %s:%d: %s == %s  (got %lld, expected %lld)\n", __FILE__, \
                   __LINE__, #actual, #expected, a_, e_);                                   \
    }                                                                                       \
  } while (0)

// Deterministic pseudo-random numbers (xorshift32), so a failing run can be repeated exactly.
struct Rng {
  std::uint32_t state;
  std::uint32_t next() {
    std::uint32_t x = state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state = x;
    return x;
  }
  double unit() {
    return static_cast<double>(next()) / 4294967296.0;
  }
};

// Every test file exports its tests as plain functions; test_main.cpp lists them.
void test_crc_and_frame();
void test_payload_layouts();
void test_golden_vectors();
void test_bit_flips();
void test_parser_stream();
void test_parser_recovery();
void test_parser_noise();
void test_robot_geometry();
void test_sequence_tracking();
void test_time_helpers();
void test_soak_bidirectional();

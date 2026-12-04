/**
 * @file test_main.cpp
 * @brief Test runner: lists every test and prints one line each.
 */

#include <cstddef>

#include "test_util.hpp"

int g_checks = 0;
int g_failures = 0;

namespace {
struct TestCase {
  const char* name;
  void (*run)();
};

const TestCase kTests[] = {
    {"crc and frame encode/decode", test_crc_and_frame},
    {"payload byte layouts", test_payload_layouts},
    {"golden vectors", test_golden_vectors},
    {"every 1-3 bit error found", test_bit_flips},
    {"parser: stream splitting", test_parser_stream},
    {"parser: recovery", test_parser_recovery},
    {"parser: noise", test_parser_noise},
    {"robot geometry", test_robot_geometry},
    {"sequence tracking", test_sequence_tracking},
    {"time helpers", test_time_helpers},
    {"soak: bidirectional traffic", test_soak_bidirectional},
};
}  // namespace

int main() {
  int failed_tests = 0;
  for (const TestCase& test : kTests) {
    const int before = g_failures;
    test.run();
    const bool ok = g_failures == before;
    std::printf("%-4s %s\n", ok ? "ok" : "FAIL", test.name);
    if (!ok)
      ++failed_tests;
  }
  std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
  return failed_tests == 0 ? 0 : 1;
}

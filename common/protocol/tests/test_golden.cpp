/**
 * @file test_golden.cpp
 * @brief Checks the library against tests/vectors/golden_frames.txt, made by tools/gen_golden.py.
 *
 * The library must produce and accept exactly those bytes: they come from a separate
 * implementation of the specification, in another language.
 */

#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include "test_util.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

#ifndef UET_AMR_VECTORS_DIR
#error "UET_AMR_VECTORS_DIR must point at tests/vectors"
#endif

namespace {

int hex_value(char c) {
  if (c >= '0' && c <= '9')
    return c - '0';
  if (c >= 'a' && c <= 'f')
    return c - 'a' + 10;
  if (c >= 'A' && c <= 'F')
    return c - 'A' + 10;
  return -1;
}

// Returns the number of bytes decoded, 0 if the text is not valid hex or does not fit.
std::size_t hex_to_bytes(const std::string& hex, std::uint8_t* out, std::size_t capacity) {
  if (hex.size() % 2 != 0 || hex.size() / 2 > capacity)
    return 0;
  for (std::size_t i = 0; i < hex.size() / 2; ++i) {
    const int hi = hex_value(hex[2 * i]);
    const int lo = hex_value(hex[2 * i + 1]);
    if (hi < 0 || lo < 0)
      return 0;
    out[i] = static_cast<std::uint8_t>(hi * 16 + lo);
  }
  return hex.size() / 2;
}

// The values each named vector must carry, entered by hand. They repeat the numbers in
// gen_golden.py on purpose: two separate entries of the same numbers must agree.
bool expected_payload(const std::string& name, uet_amr::Payload& payload) {
  namespace flag = uet_amr::command_flag;
  if (name == "motion_forward") {
    payload = uet_amr::MotionCommand{500, 0, 100, flag::kEnable, 7}.pack();
  } else if (name == "motion_reverse_turn") {
    payload =
        uet_amr::MotionCommand{-300, -1500, 150,
                               static_cast<std::uint16_t>(flag::kEnable | flag::kBrakeHold), 65535}
            .pack();
  } else if (name == "motion_safe_stop_synthetic") {
    payload =
        uet_amr::MotionCommand{0, 0, 100,
                               static_cast<std::uint16_t>(flag::kEnable | flag::kSynthetic), 0}
            .pack();
  } else if (name == "feedback_typical") {
    payload = uet_amr::FastFeedback{123456, -654321, 1234, -1234, 0x00020101u, 7, 25}.pack();
  } else if (name == "feedback_extremes") {
    payload = uet_amr::FastFeedback{INT32_MIN,   INT32_MAX, INT16_MIN, INT16_MAX,
                                    0xFFFFFFFFu, 0xFFFF,    0xFFFF}
                  .pack();
  } else if (name == "telemetry_typical") {
    payload = uet_amr::SlowTelemetry{36200, -150, 253, 0x0031, 0x00000003u, 12, 3}.pack();
  } else if (name == "config_set") {
    payload =
        uet_amr::ConfigCommand{uet_amr::Target::kBase, uet_amr::ConfigOp::kSet, 0x0102, -42}.pack();
  } else if (name == "config_response") {
    payload = uet_amr::ConfigResponse{uet_amr::Target::kBase,
                                      uet_amr::ConfigOp::kSet,
                                      0x0102,
                                      -42,
                                      uet_amr::ConfigStatus::kOk,
                                      9}
                  .pack();
  } else {
    return false;
  }
  return true;
}

}  // namespace

void test_golden_vectors() {
  std::ifstream file(std::string(UET_AMR_VECTORS_DIR) + "/golden_frames.txt");
  CHECK(file.is_open());
  if (!file.is_open())
    return;

  int records = 0;
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty() || line[0] == '#')
      continue;

    std::istringstream fields(line);
    std::string name, type_text, payload_hex, frame_hex;
    unsigned long seq = 0, timestamp = 0;
    fields >> name >> type_text >> seq >> timestamp >> payload_hex >> frame_hex;
    CHECK(!fields.fail());
    if (fields.fail())
      continue;
    ++records;

    uet_amr::Payload payload{};
    uet_amr::Wire wire{};
    CHECK_EQ(hex_to_bytes(payload_hex, payload.data(), payload.size()), uet_amr::kPayloadSize);
    CHECK_EQ(hex_to_bytes(frame_hex, wire.data(), wire.size()), uet_amr::kFrameSize);
    const auto type = static_cast<uet_amr::Type>(std::strtoul(type_text.c_str(), nullptr, 16));

    // Encoding the fields gives exactly the reference frame.
    uet_amr::Frame in;
    in.type = type;
    in.seq = static_cast<std::uint16_t>(seq);
    in.timestamp_us = static_cast<std::uint32_t>(timestamp);
    in.payload = payload;
    CHECK(uet_amr::encode(in) == wire);

    // Decoding the reference frame gives the fields back.
    uet_amr::Frame decoded;
    CHECK(uet_amr::decode(wire, decoded) == uet_amr::Status::kOk);
    CHECK(decoded.type == type);
    CHECK_EQ(decoded.seq, seq);
    CHECK_EQ(decoded.timestamp_us, timestamp);
    CHECK(decoded.payload == payload);

    // The typed values packed by the library are the reference payload.
    uet_amr::Payload expected{};
    const bool known = expected_payload(name, expected);
    CHECK(known);
    if (known)
      CHECK(expected == payload);
  }
  CHECK_EQ(records, 8);
}

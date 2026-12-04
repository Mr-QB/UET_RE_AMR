/**
 * @file test_payloads.cpp
 * @brief The byte layout of every payload, written out by hand from the specification.
 */

#include <cstring>
#include <initializer_list>

#include "test_util.hpp"
#include "uet_amr_protocol/uet_amr_protocol.hpp"

namespace {

uet_amr::Payload payload_of(std::initializer_list<std::uint8_t> bytes) {
  uet_amr::Payload p{};
  std::size_t i = 0;
  for (std::uint8_t b : bytes)
    p[i++] = b;
  return p;
}

}  // namespace

void test_payload_layouts() {
  {  // MotionCommand
    const uet_amr::Payload expected = payload_of({
        0x18,
        0xFC,
        0xFF,
        0xFF,  // linear  = -1000 mm/s
        0xDC,
        0x05,
        0x00,
        0x00,  // angular =  1500 mrad/s
        0x64,
        0x00,  // timeout = 100 ms
        0x03,
        0x00,  // flags   = enable | brake hold
        0x34,
        0x12,  // origin  = 0x1234
    });
    uet_amr::MotionCommand in;
    in.linear_mm_s = -1000;
    in.angular_mrad_s = 1500;
    in.timeout_ms = 100;
    in.flags = uet_amr::command_flag::kEnable | uet_amr::command_flag::kBrakeHold;
    in.origin_seq = 0x1234;

    CHECK(in.pack() == expected);
    const uet_amr::MotionCommand out = uet_amr::MotionCommand::unpack(expected);
    CHECK(out == in);
    CHECK_EQ(out.linear_mm_s, -1000);
    CHECK_EQ(out.angular_mrad_s, 1500);
    CHECK_EQ(out.origin_seq, 0x1234);
  }
  {  // FastFeedback
    const uet_amr::Payload expected = payload_of({
        0x40, 0xE2, 0x01, 0x00,  // left  =  123456 ticks
        0x0F, 0x00, 0xF6, 0xFF,  // right = -655345 ticks
        0xD2, 0x04,              // left velocity  =  1234 mrad/s
        0x2E, 0xFB,              // right velocity = -1234 mrad/s
        0x01, 0x01, 0x02, 0x00,  // base status 0x00020101
        0x07, 0x00,              // applied command seq = 7
        0x19, 0x00,              // command age = 25 (2.5 ms)
    });
    uet_amr::FastFeedback in;
    in.left_ticks = 123456;
    in.right_ticks = -655345;
    in.left_velocity_mrad_s = 1234;
    in.right_velocity_mrad_s = -1234;
    in.base_status = 0x00020101u;
    in.applied_cmd_seq = 7;
    in.cmd_age_100us = 25;

    CHECK(in.pack() == expected);
    CHECK(uet_amr::FastFeedback::unpack(expected) == in);
    CHECK(uet_amr::base_status::control_state(in.base_status) == uet_amr::ControlState::kRunning);
    CHECK_EQ(uet_amr::base_status::left_error(in.base_status), 2);
    CHECK_EQ(uet_amr::base_status::right_error(in.base_status), 0);
  }
  {  // SlowTelemetry
    const uet_amr::Payload expected = payload_of({
        0x68,
        0x8D,  // 36200 mV
        0x6A,
        0xFF,  // -150 x 10 mA = -1.5 A
        0xFD,
        0x00,  // 253 x 0.1 C = 25.3 C
        0x31,
        0x00,  // ok | Jetson fresh | motor base link ok
        0x03,
        0x00,
        0x00,
        0x00,  // faults: battery low + critical
        0x0C,
        0x00,  // Jetson link errors = 12
        0x03,
        0x00,  // motor base frames lost = 3
    });
    uet_amr::SlowTelemetry in;
    in.battery_mv = 36200;
    in.current_10ma = -150;
    in.temperature_0p1c = 253;
    in.system_status = static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(uet_amr::GatewayState::kOk) |
        uet_amr::system_status::kJetsonFresh | uet_amr::system_status::kBaseLinkOk);
    in.fault_flags = uet_amr::fault::kBatteryLow | uet_amr::fault::kBatteryCritical;
    in.jetson_rx_errors = 12;
    in.base_rx_lost = 3;

    CHECK(in.pack() == expected);
    CHECK(uet_amr::SlowTelemetry::unpack(expected) == in);
    CHECK(uet_amr::system_status::gateway_state(in.system_status) == uet_amr::GatewayState::kOk);
  }
  {  // ConfigCommand
    const uet_amr::Payload expected = payload_of({
        0x01,
        0x01,  // target base, op set
        0x02,
        0x01,  // param 0x0102
        0xD6,
        0xFF,
        0xFF,
        0xFF,  // value -42
    });
    uet_amr::ConfigCommand in;
    in.target = uet_amr::Target::kBase;
    in.op = uet_amr::ConfigOp::kSet;
    in.param_id = 0x0102;
    in.value = -42;

    CHECK(in.pack() == expected);
    CHECK(uet_amr::ConfigCommand::unpack(expected) == in);
  }
  {  // ConfigResponse
    const uet_amr::Payload expected = payload_of({
        0x01,
        0x01,  //
        0x02,
        0x01,  //
        0xD6,
        0xFF,
        0xFF,
        0xFF,  //
        0x03,
        0x00,  // status out of range, pad
        0x09,
        0x00,  // answers request seq 9
    });
    uet_amr::ConfigResponse in;
    in.target = uet_amr::Target::kBase;
    in.op = uet_amr::ConfigOp::kSet;
    in.param_id = 0x0102;
    in.value = -42;
    in.status = uet_amr::ConfigStatus::kOutOfRange;
    in.request_seq = 9;

    CHECK(in.pack() == expected);
    CHECK(uet_amr::ConfigResponse::unpack(expected) == in);
  }
  {  // Extreme values survive, including the most negative ones.
    uet_amr::FastFeedback in;
    in.left_ticks = INT32_MIN;
    in.right_ticks = INT32_MAX;
    in.left_velocity_mrad_s = INT16_MIN;
    in.right_velocity_mrad_s = INT16_MAX;
    in.base_status = 0xFFFFFFFFu;
    in.applied_cmd_seq = 0xFFFF;
    in.cmd_age_100us = 0xFFFF;
    const uet_amr::FastFeedback out = uet_amr::FastFeedback::unpack(in.pack());
    CHECK_EQ(out.left_ticks, INT32_MIN);
    CHECK_EQ(out.right_ticks, INT32_MAX);
    CHECK_EQ(out.left_velocity_mrad_s, INT16_MIN);
    CHECK_EQ(out.right_velocity_mrad_s, INT16_MAX);
    CHECK(out == in);
  }
}

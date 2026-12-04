/**
 * @file test_payloads.cpp
 * @brief The byte layout of both messages, written out by hand from the specification.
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

// What a battery reading looks like after one trip through the wire.
uet_amr::Feedback through_the_wire(std::uint32_t mv, std::int32_t ma) {
  uet_amr::Feedback in;
  in.battery_mv = mv;
  in.battery_ma = ma;
  return uet_amr::Feedback::unpack(in.pack());
}

}  // namespace

void test_payload_layouts() {
  {  // Command
    const uet_amr::Payload expected = payload_of({
        0x18,
        0xFC,  // linear  = -1000 mm/s
        0xDC,
        0x05,  // angular =  1500 mrad/s
        0x03,  // flags   = enable | brake hold
    });
    uet_amr::Command in;
    in.linear_mm_s = -1000;
    in.angular_mrad_s = 1500;
    in.flags = uet_amr::command_flag::kEnable | uet_amr::command_flag::kBrakeHold;

    CHECK(in.pack() == expected);
    const uet_amr::Command out = uet_amr::Command::unpack(expected);
    CHECK(out == in);
    CHECK_EQ(out.linear_mm_s, -1000);
    CHECK_EQ(out.angular_mrad_s, 1500);
    CHECK_EQ(out.flags, 0x03);
  }
  {  // Feedback
    const uet_amr::Payload expected = payload_of({
        0x40, 0xE2, 0x01, 0x00,  // left  =  123456 ticks
        0x0F, 0x00, 0xF6, 0xFF,  // right = -655345 ticks
        0xD2, 0x04,              // left speed  =  1234 mrad/s
        0x2E, 0xFB,              // right speed = -1234 mrad/s
        0x12, 0x57, 0xFB,        // battery: 1810 steps (36.2 V), -75 steps (-1.5 A)
        0x19,                    // temperature 25 C
        0x21, 0x00,              // status: motors enabled | battery low
        0x07, 0x00,              // command seq = 7
    });
    uet_amr::Feedback in;
    in.left_ticks = 123456;
    in.right_ticks = -655345;
    in.left_speed_mrad_s = 1234;
    in.right_speed_mrad_s = -1234;
    in.battery_mv = 36200;
    in.battery_ma = -1500;
    in.temperature_c = 25;
    in.status = uet_amr::status::kMotorsEnabled | uet_amr::status::kBatteryLow;
    in.command_seq = 7;

    CHECK(in.pack() == expected);
    const uet_amr::Feedback out = uet_amr::Feedback::unpack(expected);
    CHECK(out == in);
    CHECK_EQ(out.battery_mv, 36200);
    CHECK_EQ(out.battery_ma, -1500);
    CHECK_EQ(out.temperature_c, 25);
  }
  {  // The battery is rounded to 20 mV and 20 mA, halves away from zero.
    CHECK_EQ(through_the_wire(36000, 0).battery_mv, 36000);
    CHECK_EQ(through_the_wire(36009, 0).battery_mv, 36000);
    CHECK_EQ(through_the_wire(36010, 0).battery_mv, 36020);
    CHECK_EQ(through_the_wire(0, 29).battery_ma, 20);
    CHECK_EQ(through_the_wire(0, 30).battery_ma, 40);
    CHECK_EQ(through_the_wire(0, -29).battery_ma, -20);
    CHECK_EQ(through_the_wire(0, -30).battery_ma, -40);
    CHECK_EQ(through_the_wire(0, 0).battery_ma, 0);

    // Out of range values stop at the ends of the 12-bit fields instead of wrapping.
    CHECK_EQ(through_the_wire(81900, 0).battery_mv, 81900);
    CHECK_EQ(through_the_wire(1000000, 0).battery_mv, 81900);
    CHECK_EQ(through_the_wire(0, 40940).battery_ma, 40940);
    CHECK_EQ(through_the_wire(0, 1000000).battery_ma, 40940);
    CHECK_EQ(through_the_wire(0, -40960).battery_ma, -40960);
    CHECK_EQ(through_the_wire(0, -1000000).battery_ma, -40960);

    // The two 12-bit halves do not leak into each other.
    const uet_amr::Feedback both = through_the_wire(81900, -40960);
    CHECK_EQ(both.battery_mv, 81900);
    CHECK_EQ(both.battery_ma, -40960);
  }
  {  // Extreme values survive, including the most negative ones.
    uet_amr::Feedback in;
    in.left_ticks = INT32_MIN;
    in.right_ticks = INT32_MAX;
    in.left_speed_mrad_s = INT16_MIN;
    in.right_speed_mrad_s = INT16_MAX;
    in.battery_mv = 81900;
    in.battery_ma = -40960;
    in.temperature_c = INT8_MIN;
    in.status = 0xFFFF;
    in.command_seq = 0xFFFF;
    const uet_amr::Feedback out = uet_amr::Feedback::unpack(in.pack());
    CHECK_EQ(out.left_ticks, INT32_MIN);
    CHECK_EQ(out.right_ticks, INT32_MAX);
    CHECK_EQ(out.left_speed_mrad_s, INT16_MIN);
    CHECK_EQ(out.right_speed_mrad_s, INT16_MAX);
    CHECK_EQ(out.temperature_c, INT8_MIN);
    CHECK(out == in);

    uet_amr::Command command;
    command.linear_mm_s = INT16_MIN;
    command.angular_mrad_s = INT16_MAX;
    command.flags = 0xFF;
    CHECK(uet_amr::Command::unpack(command.pack()) == command);
  }
}

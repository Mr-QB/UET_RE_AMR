/**
 * @file payloads.cpp
 * @brief pack() and unpack() of the two messages: the byte layout of the payload.
 */

#include "uet_amr_protocol/payloads.hpp"

#include "uet_amr_protocol/little_endian.hpp"

namespace uet_amr {

using little_endian::get_i16;
using little_endian::get_i32;
using little_endian::get_i8;
using little_endian::get_u16;
using little_endian::get_u32;
using little_endian::put_i16;
using little_endian::put_i32;
using little_endian::put_u16;

namespace {

// Round a mV or mA value to the nearest step, halves away from zero, and keep it inside 12 bits.
std::uint32_t voltage_steps(std::uint32_t mv) {
  const std::uint32_t steps = (mv + kBatteryVoltageStepMv / 2) / kBatteryVoltageStepMv;
  return steps > 0xFFFu ? 0xFFFu : steps;
}

std::int32_t current_steps(std::int32_t ma) {
  const std::int32_t half = kBatteryCurrentStepMa / 2;
  const std::int32_t steps =
      ma >= 0 ? (ma + half) / kBatteryCurrentStepMa : -((-ma + half) / kBatteryCurrentStepMa);
  return steps > 2047 ? 2047 : (steps < -2048 ? -2048 : steps);
}

}  // namespace

// Command: i16 linear, i16 angular, u8 flags, 17 reserved.
Payload Command::pack() const {
  Payload p{};
  put_i16(&p[0], linear_mm_s);
  put_i16(&p[2], angular_mrad_s);
  p[4] = flags;
  return p;
}

Command Command::unpack(const Payload& p) {
  Command c;
  c.linear_mm_s = get_i16(&p[0]);
  c.angular_mrad_s = get_i16(&p[2]);
  c.flags = p[4];
  return c;
}

// Feedback: i32 left, i32 right, i16 left speed, i16 right speed, 24-bit battery (voltage in the
// low 12 bits, current in the high 12), i8 temperature, u16 status, u16 command seq, 2 reserved.
Payload Feedback::pack() const {
  Payload p{};
  put_i32(&p[0], left_ticks);
  put_i32(&p[4], right_ticks);
  put_i16(&p[8], left_speed_mrad_s);
  put_i16(&p[10], right_speed_mrad_s);

  const std::uint32_t battery =
      voltage_steps(battery_mv) |
      ((static_cast<std::uint32_t>(current_steps(battery_ma)) & 0xFFFu) << 12);
  p[12] = static_cast<std::uint8_t>(battery & 0xFFu);
  p[13] = static_cast<std::uint8_t>((battery >> 8) & 0xFFu);
  p[14] = static_cast<std::uint8_t>((battery >> 16) & 0xFFu);

  p[15] = static_cast<std::uint8_t>(temperature_c);
  put_u16(&p[16], status);
  put_u16(&p[18], command_seq);
  return p;
}

Feedback Feedback::unpack(const Payload& p) {
  Feedback f;
  f.left_ticks = get_i32(&p[0]);
  f.right_ticks = get_i32(&p[4]);
  f.left_speed_mrad_s = get_i16(&p[8]);
  f.right_speed_mrad_s = get_i16(&p[10]);

  const std::uint32_t battery = static_cast<std::uint32_t>(p[12]) |
                                (static_cast<std::uint32_t>(p[13]) << 8) |
                                (static_cast<std::uint32_t>(p[14]) << 16);
  const std::int32_t current = static_cast<std::int32_t>((battery >> 12) & 0xFFFu);
  f.battery_mv = (battery & 0xFFFu) * kBatteryVoltageStepMv;
  f.battery_ma = (current >= 0x800 ? current - 0x1000 : current) * kBatteryCurrentStepMa;

  f.temperature_c = get_i8(&p[15]);
  f.status = get_u16(&p[16]);
  f.command_seq = get_u16(&p[18]);
  return f;
}

}  // namespace uet_amr

/**
 * @file payloads.cpp
 * @brief pack() and unpack() of every payload: the byte layout of each packet type.
 */

#include "uet_amr_protocol/payloads.hpp"

#include "byte_order.hpp"

namespace uet_amr {

using detail::get_i16;
using detail::get_i32;
using detail::get_u16;
using detail::get_u32;
using detail::put_i16;
using detail::put_i32;
using detail::put_u16;
using detail::put_u32;

// MotionCommand: i32 linear, i32 angular, u16 timeout, u16 flags, u16 origin_seq, 6 reserved.
Payload MotionCommand::pack() const {
  Payload p{};
  put_i32(&p[0], linear_mm_s);
  put_i32(&p[4], angular_mrad_s);
  put_u16(&p[8], timeout_ms);
  put_u16(&p[10], flags);
  put_u16(&p[12], origin_seq);
  return p;
}

MotionCommand MotionCommand::unpack(const Payload& p) {
  MotionCommand c;
  c.linear_mm_s = get_i32(&p[0]);
  c.angular_mrad_s = get_i32(&p[4]);
  c.timeout_ms = get_u16(&p[8]);
  c.flags = get_u16(&p[10]);
  c.origin_seq = get_u16(&p[12]);
  return c;
}

// FastFeedback: i32 left, i32 right, i16 left_vel, i16 right_vel, u32 status, u16 ack, u16 age.
Payload FastFeedback::pack() const {
  Payload p{};
  put_i32(&p[0], left_ticks);
  put_i32(&p[4], right_ticks);
  put_i16(&p[8], left_velocity_mrad_s);
  put_i16(&p[10], right_velocity_mrad_s);
  put_u32(&p[12], base_status);
  put_u16(&p[16], applied_cmd_seq);
  put_u16(&p[18], cmd_age_100us);
  return p;
}

FastFeedback FastFeedback::unpack(const Payload& p) {
  FastFeedback f;
  f.left_ticks = get_i32(&p[0]);
  f.right_ticks = get_i32(&p[4]);
  f.left_velocity_mrad_s = get_i16(&p[8]);
  f.right_velocity_mrad_s = get_i16(&p[10]);
  f.base_status = get_u32(&p[12]);
  f.applied_cmd_seq = get_u16(&p[16]);
  f.cmd_age_100us = get_u16(&p[18]);
  return f;
}

// SlowTelemetry: u16 mV, i16 10mA, i16 0.1C, u16 status, u32 faults, u16, u16, 4 reserved.
Payload SlowTelemetry::pack() const {
  Payload p{};
  put_u16(&p[0], battery_mv);
  put_i16(&p[2], current_10ma);
  put_i16(&p[4], temperature_0p1c);
  put_u16(&p[6], system_status);
  put_u32(&p[8], fault_flags);
  put_u16(&p[12], jetson_rx_errors);
  put_u16(&p[14], base_rx_lost);
  return p;
}

SlowTelemetry SlowTelemetry::unpack(const Payload& p) {
  SlowTelemetry t;
  t.battery_mv = get_u16(&p[0]);
  t.current_10ma = get_i16(&p[2]);
  t.temperature_0p1c = get_i16(&p[4]);
  t.system_status = get_u16(&p[6]);
  t.fault_flags = get_u32(&p[8]);
  t.jetson_rx_errors = get_u16(&p[12]);
  t.base_rx_lost = get_u16(&p[14]);
  return t;
}

// ConfigCommand: u8 target, u8 op, u16 param, i32 value, 12 reserved.
Payload ConfigCommand::pack() const {
  Payload p{};
  p[0] = static_cast<std::uint8_t>(target);
  p[1] = static_cast<std::uint8_t>(op);
  put_u16(&p[2], param_id);
  put_i32(&p[4], value);
  return p;
}

ConfigCommand ConfigCommand::unpack(const Payload& p) {
  ConfigCommand c;
  c.target = static_cast<Target>(p[0]);
  c.op = static_cast<ConfigOp>(p[1]);
  c.param_id = get_u16(&p[2]);
  c.value = get_i32(&p[4]);
  return c;
}

// ConfigResponse: u8 target, u8 op, u16 param, i32 value, u8 status, 1 pad, u16 request_seq, 8
// reserved.
Payload ConfigResponse::pack() const {
  Payload p{};
  p[0] = static_cast<std::uint8_t>(target);
  p[1] = static_cast<std::uint8_t>(op);
  put_u16(&p[2], param_id);
  put_i32(&p[4], value);
  p[8] = static_cast<std::uint8_t>(status);
  put_u16(&p[10], request_seq);
  return p;
}

ConfigResponse ConfigResponse::unpack(const Payload& p) {
  ConfigResponse r;
  r.target = static_cast<Target>(p[0]);
  r.op = static_cast<ConfigOp>(p[1]);
  r.param_id = get_u16(&p[2]);
  r.value = get_i32(&p[4]);
  r.status = static_cast<ConfigStatus>(p[8]);
  r.request_seq = get_u16(&p[10]);
  return r;
}

}  // namespace uet_amr

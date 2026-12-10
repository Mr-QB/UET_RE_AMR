/**
 * @file test_hover.cpp
 * @brief The hover motor base against a fake hoverboard controller, and with the gateway on top.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "hover_motor_base.hpp"
#include "test_util.hpp"
#include "uet_amr_gateway/gateway.hpp"
#include "uet_amr_protocol/little_endian.hpp"

namespace {

using namespace uet_amr_fw;
using uet_amr_gateway::MotorSample;
using uet_amr_gateway::MotorTarget;

// A hover UART: feed() queues what the controller "sends"; every write is kept with its time.
class FakeStream : public ByteStream {
 public:
  std::size_t read(std::uint8_t* data, std::size_t max_length) override {
    std::size_t n = 0;
    while (n < max_length && !rx.empty()) {
      data[n++] = rx.front();
      rx.erase(rx.begin());
    }
    return n;
  }
  void write(const std::uint8_t* data, std::size_t length) override {
    CHECK_EQ(length, kHoverCommandSize);
    HoverCommandWire wire{};
    std::copy(data, data + length, wire.begin());
    writes.push_back({*clock_us, wire});
  }

  // Feedback as the STM32 sends it: 14 bytes, int16 rpm for right then left (left negated),
  // counters mod 9000.
  void feed(int left_rpm, int right_rpm, int left_count, int right_count) {
    feed_raw(static_cast<std::int16_t>(-left_rpm), static_cast<std::int16_t>(right_rpm), left_count,
             right_count);
  }

  void feed_raw(std::int16_t raw_left, std::int16_t raw_right, int left_count, int right_count) {
    const std::uint16_t seq = seq_++;
    const std::uint16_t words[] = {kHoverStartFrame,
                                   static_cast<std::uint16_t>(raw_right),
                                   static_cast<std::uint16_t>(raw_left),
                                   static_cast<std::uint16_t>(right_count),
                                   static_cast<std::uint16_t>(left_count),
                                   seq};
    std::uint16_t checksum = 0;
    for (std::uint16_t word : words) {
      checksum ^= word;
    }
    for (std::uint16_t word : words) {
      rx.push_back(static_cast<std::uint8_t>(word & 0xFF));
      rx.push_back(static_cast<std::uint8_t>(word >> 8));
    }
    rx.push_back(static_cast<std::uint8_t>(checksum & 0xFF));
    rx.push_back(static_cast<std::uint8_t>(checksum >> 8));
  }

  HoverCommand last_command() const {
    const HoverCommandWire& w = writes.back().second;
    HoverCommand c;
    c.speed_l = static_cast<std::int16_t>(w[2] | (w[3] << 8));
    c.speed_r = static_cast<std::int16_t>(w[4] | (w[5] << 8));
    c.mode = w[6];
    return c;
  }

  std::vector<std::uint8_t> rx;
  std::vector<std::pair<std::uint32_t, HoverCommandWire>> writes;
  const std::uint32_t* clock_us = nullptr;

 private:
  std::uint16_t seq_ = 0;
};

MotorTarget target(double left, double right, bool enable = true, bool brake = false) {
  MotorTarget t;
  t.left_rad_s = left;
  t.right_rad_s = right;
  t.enable = enable;
  t.brake_hold = brake;
  return t;
}

}  // namespace

void test_hover_ticks() {
  FakeStream stream;
  std::uint32_t now = 1000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  MotorSample s;

  // The first frame only sets the baseline, wherever the counters happen to be.
  stream.feed(0, 0, 4000, 7000);
  CHECK(base.update(now, s));
  CHECK_EQ(s.left_tick_delta, 0);
  CHECK_EQ(s.right_tick_delta, 0);

  now += 10000;
  stream.feed(0, 0, 4012, 6990);
  CHECK(base.update(now, s));
  CHECK_EQ(s.left_tick_delta, 12);
  CHECK_EQ(s.right_tick_delta, -10);

  // The counters wrap at 9000, in both directions. (Start from a new baseline near the wrap.)
  now += 300000;
  base.update(now, s);
  now += 10000;
  stream.feed(0, 0, 8995, 4);
  base.update(now, s);
  now += 10000;
  stream.feed(0, 0, 5, 8996);
  CHECK(base.update(now, s));
  CHECK_EQ(s.left_tick_delta, 10);
  CHECK_EQ(s.right_tick_delta, -8);

  // Two frames in one update: the movement is summed.
  now += 10000;
  stream.feed(0, 0, 10, 8990);
  stream.feed(0, 0, 15, 8984);
  CHECK(base.update(now, s));
  CHECK_EQ(s.left_tick_delta, 10);
  CHECK_EQ(s.right_tick_delta, -12);

  // A gap in the feedback (a restart or a cable) hides movement: no jump, just a new baseline.
  now += 300000;
  base.update(now, s);
  now += 10000;
  stream.feed(0, 0, 3000, 2000);
  CHECK(base.update(now, s));
  CHECK_EQ(s.left_tick_delta, 0);
  CHECK_EQ(s.right_tick_delta, 0);
  now += 10000;
  stream.feed(0, 0, 3005, 2003);
  CHECK(base.update(now, s));
  CHECK_EQ(s.left_tick_delta, 5);
  CHECK_EQ(s.right_tick_delta, 3);
}

void test_hover_speeds() {
  FakeStream stream;
  std::uint32_t now = 1000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  MotorSample s;
  stream.feed(60, -30, 0, 0);
  CHECK(base.update(now, s));
  CHECK(std::fabs(s.left_speed_mrad_s - 60 * kMradSPerRpm) <= 1.0);
  CHECK(std::fabs(s.right_speed_mrad_s + 30 * kMradSPerRpm) <= 1.0);
  CHECK_EQ(s.sample_us, now);
}

void test_hover_garbage_is_ignored() {
  FakeStream stream;
  std::uint32_t now = 1000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  MotorSample s;
  for (int i = 0; i < 100; ++i) {
    stream.rx.push_back(static_cast<std::uint8_t>(i * 37));
  }
  CHECK(!base.update(now, s));
  stream.feed(10, 10, 100, 100);
  stream.rx[5] ^= 0x10;  // a corrupted frame
  CHECK(!base.update(now + 10000, s));
}

// A corrupt frame that still passes the checksum must not show up as a burst of ticks.
void test_hover_tick_spike() {
  FakeStream stream;
  std::uint32_t now = 1000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  MotorSample s;
  int biggest = 0, total = 0;
  auto frame = [&](int left, int right) {
    now += 10000;
    stream.feed(0, 0, left, right);
    if (base.update(now, s)) {
      biggest = std::max({biggest, std::abs(s.left_tick_delta), std::abs(s.right_tick_delta)});
      total += s.left_tick_delta;
    }
  };
  frame(1000, 1000);
  frame(1012, 1000);
  frame(5000, 1000);  // corrupt: a valid frame with a counter that cannot be right
  frame(1024, 1000);
  CHECK(biggest <= kMaxTickDelta);
  CHECK_EQ(total, 24);  // the real movement is all there
}

void test_hover_counter_range() {
  FakeStream stream;
  std::uint32_t now = 1000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  MotorSample s;
  stream.feed(0, 0, 100, 100);
  CHECK(base.update(now, s));
  now += 10000;
  stream.feed(0, 0, 9000, 100);  // the counters only count 0..8999
  CHECK(!base.update(now, s));
  now += 10000;
  stream.feed(0, 0, -5, 100);
  CHECK(!base.update(now, s));
  now += 10000;
  stream.feed(0, 0, 105, 100);
  CHECK(base.update(now, s));
  CHECK_EQ(s.left_tick_delta, 5);
}

// If the counters really did jump (the STM32 restarted), the new ones are taken after a few frames.
void test_hover_real_jump() {
  FakeStream stream;
  std::uint32_t now = 1000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  MotorSample s;
  stream.feed(0, 0, 1000, 1000);
  CHECK(base.update(now, s));
  for (int i = 1; i < kRejectsBeforeRebaseline; ++i) {
    now += 10000;
    stream.feed(0, 0, 3000, 3000);
    CHECK(!base.update(now, s));
  }
  now += 10000;
  stream.feed(0, 0, 3000, 3000);
  CHECK(base.update(now, s));  // taken as the new baseline
  CHECK_EQ(s.left_tick_delta, 0);
  now += 10000;
  stream.feed(0, 0, 3012, 2995);
  CHECK(base.update(now, s));
  CHECK_EQ(s.left_tick_delta, 12);
  CHECK_EQ(s.right_tick_delta, -5);
}

void test_hover_commands() {
  const double wheel = 30 / kRpmPerRadS;
  HoverCommand c = HoverMotorBase::to_command(target(wheel, -wheel));
  CHECK_EQ(c.mode, kDriveModeSpeed);
  CHECK_EQ(c.speed_l, 30);
  CHECK_EQ(c.speed_r, -30);

  // Over the limit: both wheels slow down by the same factor, so the curve is kept.
  c = HoverMotorBase::to_command(target(200.0 / kRpmPerRadS, 100.0 / kRpmPerRadS));
  CHECK_EQ(c.speed_l, kMaxCmdRpm);
  CHECK(std::abs(c.speed_r - kMaxCmdRpm / 2) <= 1);

  // Not enabled: coast, or hold the wheels if asked.
  c = HoverMotorBase::to_command(target(5, 5, false, false));
  CHECK_EQ(c.mode, kDriveModeCoast);
  CHECK(c.speed_l == 0 && c.speed_r == 0);
  c = HoverMotorBase::to_command(target(0, 0, false, true));
  CHECK_EQ(c.mode, kDriveModeLock);

  // Enabled at standstill with the brake: hold.
  c = HoverMotorBase::to_command(target(0, 0, true, true));
  CHECK_EQ(c.mode, kDriveModeLock);
  c = HoverMotorBase::to_command(target(0, 0, true, false));
  CHECK_EQ(c.mode, kDriveModeSpeed);
}

void test_hover_send_schedule() {
  FakeStream stream;
  std::uint32_t now = 1000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  MotorSample s;
  for (int ms = 0; ms < 1000; ++ms) {
    now += 1000;
    base.set_target(target(ms * 0.001, 0));  // the target changes every millisecond
    base.update(now, s);
  }
  CHECK(stream.writes.size() >= 99 && stream.writes.size() <= 101);
  for (std::size_t i = 1; i < stream.writes.size(); ++i) {
    const long gap = uet_amr::ts_diff(stream.writes[i].first, stream.writes[i - 1].first);
    CHECK(gap >= 9000);  // never two frames close together: the STM32 would drop both
  }
}

// The gateway on top of the hover base, against a fake STM32 that follows the command.
void test_hover_controlled_stop() {
  FakeStream stream;
  std::uint32_t now = 100000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  uet_amr_gateway::Gateway gateway(base);
  std::uint16_t seq = 0;
  int count_l = 0, count_r = 0;
  int speed_rpm = 0;
  std::vector<HoverCommand> sent;

  auto run = [&](int ms, bool command) {
    for (int i = 0; i < ms; ++i) {
      now += 1000;
      if (command && i % 10 == 0) {
        uet_amr::Command c;
        c.linear_mm_s = 300;
        c.flags = uet_amr::command_flag::kEnable;
        uet_amr::Frame frame;
        frame.seq = seq++;
        frame.timestamp_us = now;
        frame.payload = c.pack();
        const uet_amr::Wire wire = uet_amr::encode(frame);
        gateway.receive(wire.data(), wire.size(), now);
      }
      const std::size_t before = stream.writes.size();
      uet_amr::Wire out;
      gateway.step(now, out);
      if (stream.writes.size() > before) {
        const HoverCommand cmd = stream.last_command();
        sent.push_back(cmd);
        if (cmd.mode == kDriveModeSpeed) {  // the fake controller follows the command, loosely
          speed_rpm = cmd.speed_l;
        } else {
          speed_rpm = speed_rpm / 2;  // coasting or locked: it slows down by itself
        }
        count_l = (count_l + speed_rpm) % 9000;
        count_r = (count_r + speed_rpm) % 9000;
        stream.feed(speed_rpm, speed_rpm, count_l, count_r);
      }
    }
  };

  run(1500, true);
  CHECK(speed_rpm > 20);

  // Commands stop (the Jetson dies): the robot is driven down, not released while moving.
  sent.clear();
  run(2500, false);
  int released_while_moving = 0;
  bool reached_zero_in_speed_mode = false;
  for (std::size_t i = 0; i < sent.size(); ++i) {
    if (sent[i].mode != kDriveModeSpeed && i > 0 && sent[i - 1].speed_l != 0) {
      ++released_while_moving;
    }
    if (sent[i].mode == kDriveModeSpeed && sent[i].speed_l == 0) {
      reached_zero_in_speed_mode = true;
    }
  }
  CHECK_EQ(released_while_moving, 0);
  CHECK(reached_zero_in_speed_mode);
  CHECK_EQ(sent.back().mode, kDriveModeCoast);  // and once stopped it lets go
  CHECK_EQ(sent.back().speed_l, 0);
}

// Speeds are int16 rpm in both directions, so they are not limited to what a byte holds.
void test_hover_wide_speeds() {
  FakeStream stream;
  std::uint32_t now = 1000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  MotorSample s;

  stream.feed(300, -250, 0, 0);
  CHECK(base.update(now, s));
  CHECK(std::fabs(s.left_speed_mrad_s - 300 * kMradSPerRpm) <= 1.0);
  CHECK(std::fabs(s.right_speed_mrad_s + 250 * kMradSPerRpm) <= 1.0);

  // The extremes of int16 do not wrap around or overflow.
  now += 10000;
  stream.feed_raw(INT16_MIN, INT16_MAX, 0, 0);  // left raw -32768 is +32767 forward
  CHECK(base.update(now, s));
  CHECK_EQ(s.left_speed_mrad_s, INT16_MAX);  // saturates in mrad/s
  CHECK_EQ(s.right_speed_mrad_s, INT16_MAX);

  // The command side uses the same int16 rpm.
  const HoverCommandWire wire = encode_hover_command({-1000, 1000, kDriveModeSpeed});
  CHECK_EQ(static_cast<std::int16_t>(wire[2] | (wire[3] << 8)), -1000);
  CHECK_EQ(static_cast<std::int16_t>(wire[4] | (wire[5] << 8)), 1000);
}

// A command far above the cap must not wind the ramp up past it: the base is never asked for more,
// and the stop is not delayed.
void test_hard_cap_before_ramp() {
  FakeStream stream;
  std::uint32_t now = 100000;
  stream.clock_us = &now;
  HoverMotorBase base(stream);
  uet_amr_gateway::Gateway gateway(base);
  std::uint16_t seq = 0;

  auto step = [&](bool command) {
    now += 1000;
    if (command && (now / 1000) % 10 == 0) {
      uet_amr::Command c;
      c.linear_mm_s = 2000;  // far above what the base may do
      c.angular_mrad_s = 500;
      c.flags = uet_amr::command_flag::kEnable;
      uet_amr::Frame frame;
      frame.seq = seq++;
      frame.timestamp_us = now;
      frame.payload = c.pack();
      const uet_amr::Wire wire = uet_amr::encode(frame);
      gateway.receive(wire.data(), wire.size(), now);
    }
    uet_amr::Wire out;
    gateway.step(now, out);
  };

  for (int i = 0; i < 6000; ++i) {
    step(true);
  }
  int highest = 0;
  for (const auto& written : stream.writes) {
    const auto l = static_cast<std::int16_t>(written.second[2] | (written.second[3] << 8));
    const auto r = static_cast<std::int16_t>(written.second[4] | (written.second[5] << 8));
    highest = std::max({highest, std::abs(static_cast<int>(l)), std::abs(static_cast<int>(r))});
  }
  CHECK_EQ(highest, kMaxCmdRpm);  // reaches the cap, never passes it

  // The curve is kept: left and right keep their ratio at the cap.
  const HoverCommand at_cap = stream.last_command();
  double left = 0.0, right = 0.0;
  uet_amr::robot::to_wheels({2000, 500}, left, right);
  CHECK(std::fabs(static_cast<double>(at_cap.speed_r) / at_cap.speed_l - right / left) < 0.02);

  // Silence. With the cap before the ramp, stopping takes cap / decel plus the command timeout,
  // not the time a ramp from 24 rad/s would.
  stream.writes.clear();
  int ms_until_zero = -1;
  for (int i = 0; i < 4000 && ms_until_zero < 0; ++i) {
    step(false);
    if (!stream.writes.empty() && stream.last_command().speed_l == 0 &&
        stream.last_command().speed_r == 0) {
      ms_until_zero = i;
    }
  }
  const double cap_rad_s = kMaxCmdRpm / kRpmPerRadS;
  const double expected_ms =
      uet_amr::config::kCommandTimeoutMs + 1000.0 * cap_rad_s / uet_amr_gateway::kMaxWheelDecel;
  CHECK(ms_until_zero > 0);
  CHECK(ms_until_zero <= expected_ms + 50);
}

void test_hover_drop_count() {
  HoverParser parser;
  std::uint32_t now = 0xFFFFF000u;  // the clock wraps during the test
  auto feed = [&](std::uint32_t after_ms, std::uint16_t seq) {
    now += after_ms * 1000u;
    std::uint8_t wire[uet_amr_fw::kHoverFeedbackSize] = {};
    uet_amr::little_endian::put_u16(wire, uet_amr_fw::kHoverStartFrame);
    uet_amr::little_endian::put_u16(wire + 10, seq);
    uet_amr::little_endian::put_u16(wire + 12, uet_amr_fw::kHoverStartFrame ^ seq);
    uet_amr_fw::HoverFeedback out;
    for (const std::uint8_t byte : wire) {
      parser.feed(byte, now, out);
    }
    return parser.dropped_packets();
  };

  CHECK_EQ(feed(0, 65535), 0u);
  CHECK_EQ(feed(2, 0), 0u);            // wrap
  CHECK_EQ(feed(6, 3), 2u);            // two lost
  CHECK_EQ(feed(0, 3), 2u);            // repeat
  CHECK_EQ(feed(10000, 5003), 5001u);  // long outage: the number matches the time
  CHECK_EQ(parser.restarts(), 0u);
  CHECK_EQ(feed(3000, 100), 5001u);  // restart: it does not
  CHECK_EQ(parser.restarts(), 1u);
  CHECK_EQ(feed(1000, 101), 5001u);  // the next frame, read late
  CHECK_EQ(feed(1000, 20), 5001u);   // restart soon after the last one
  CHECK_EQ(parser.restarts(), 2u);
  CHECK_EQ(feed(10000, 200), 5001u);  // restart that looks like a short step forward
  CHECK_EQ(parser.restarts(), 3u);
  CHECK_EQ(feed(0, 300), 5100u);  // frames lost while loop() was stalled
  CHECK_EQ(parser.restarts(), 3u);
  CHECK_EQ(feed(1990, 1320), 6119u);  // just under 2 s, but past 1000 frames
  CHECK_EQ(parser.restarts(), 3u);
}

/**
 * @file test_gateway.cpp
 * @brief The gateway against a scripted motor base and a scripted Jetson.
 */

#include <cmath>
#include <vector>

#include "test_util.hpp"
#include "uet_amr_gateway/gateway.hpp"
#include "uet_amr_gateway/simulated_motor_base.hpp"

void test_hover_ticks();
void test_hover_speeds();
void test_hover_garbage_is_ignored();
void test_hover_commands();
void test_hover_send_schedule();
void test_hover_controlled_stop();
void test_hover_wide_speeds();
void test_hover_drop_count();
void test_hover_tick_spike();
void test_hover_counter_range();
void test_hover_real_jump();
void test_hard_cap_before_ramp();

int g_checks = 0;
int g_failures = 0;

namespace {

using uet_amr::Command;
using uet_amr::Feedback;
namespace flag = uet_amr::command_flag;
namespace status = uet_amr::status;
using namespace uet_amr_gateway;

// A base that records what it is asked and reports what the test tells it to.
class ScriptedBase : public MotorBase {
 public:
  void set_target(const MotorTarget& t) override {
    target = t;
  }
  void clear_faults() override {
    ++clears;
  }
  bool update(std::uint32_t now_us, MotorSample& s) override {
    if (silent) {
      return false;
    }
    s = sample;
    s.sample_us = now_us;
    if (deltas_once) {
      sample.left_tick_delta = sample.right_tick_delta = 0;
    }
    return true;
  }
  MotorTarget target;
  MotorSample sample;
  int clears = 0;
  bool silent = false;
  bool deltas_once = false;  // report the tick deltas once, not on every sample
};

// The Jetson and the clock, around one gateway.
struct Rig {
  explicit Rig(MotorBase& base) : gateway(base) {
  }

  void send(const Command& command) {
    uet_amr::Frame frame;
    frame.seq = tx_seq++;
    frame.timestamp_us = now_us;
    frame.payload = command.pack();
    const uet_amr::Wire wire = uet_amr::encode(frame);
    gateway.receive(wire.data(), wire.size(), now_us);
    last_send_us = now_us;
  }

  // Advance the clock by any amount and run the gateway once, collecting its feedback.
  void advance_us(std::uint32_t step_us) {
    now_us += step_us;
    uet_amr::Wire wire;
    if (gateway.step(now_us, wire)) {
      uet_amr::Frame frame;
      CHECK(uet_amr::decode(wire, frame) == uet_amr::Status::kOk);
      last_frame = frame;
      last = Feedback::unpack(frame.payload);
      frames.push_back(frame);
      ++count;
    }
  }

  // Advance 1 ms at a time, collecting the feedback frames.
  void run_ms(int ms, const Command* renew = nullptr) {
    for (int i = 0; i < ms; ++i) {
      now_us += 1000;
      if (renew && i % 10 == 0) {
        send(*renew);
      }
      now_us -= 1000;
      advance_us(1000);
    }
  }

  Gateway gateway;
  std::uint32_t now_us = 100000;
  std::uint32_t last_send_us = 0;
  std::uint16_t tx_seq = 0;
  uet_amr::Frame last_frame;
  Feedback last;
  std::vector<uet_amr::Frame> frames;
  int count = 0;
};

Command drive(int linear_mm_s, int angular_mrad_s, std::uint8_t flags = flag::kEnable) {
  Command c;
  c.linear_mm_s = static_cast<std::int16_t>(linear_mm_s);
  c.angular_mrad_s = static_cast<std::int16_t>(angular_mrad_s);
  c.flags = flags;
  return c;
}

}  // namespace

void test_command_to_wheels() {
  ScriptedBase base;
  Rig rig(base);
  const Command c = drive(300, 0);
  rig.run_ms(1000, &c);
  double left = 0, right = 0;
  uet_amr::robot::to_wheels({300, 0}, left, right);
  CHECK(std::fabs(base.target.left_rad_s - left) < 1e-6);
  CHECK(std::fabs(base.target.right_rad_s - right) < 1e-6);
  CHECK(base.target.enable);
  CHECK((rig.last.status & status::kMotorsEnabled) != 0);
  CHECK((rig.last.status & status::kCommandTimeout) == 0);

  // Turning on the spot: the wheels go opposite ways.
  const Command spin = drive(0, 500);
  rig.run_ms(1000, &spin);
  CHECK(base.target.left_rad_s < -0.1);
  CHECK(base.target.right_rad_s > 0.1);
}

void test_no_enable_flag() {
  ScriptedBase base;
  Rig rig(base);
  const Command c = drive(300, 0, 0);
  rig.run_ms(500, &c);
  CHECK(base.target.left_rad_s == 0.0 && base.target.right_rad_s == 0.0);
  CHECK((rig.last.status & status::kMotorsEnabled) == 0);
  CHECK((rig.last.status & status::kCommandTimeout) == 0);
}

void test_command_timeout() {
  ScriptedBase base;
  Rig rig(base);
  const Command c = drive(300, 0);
  rig.run_ms(1000, &c);
  CHECK(base.target.left_rad_s > 3.0);

  // Commands stop: nothing changes within the timeout, then the robot is stopped for good.
  rig.run_ms(50);
  CHECK((rig.last.status & status::kCommandTimeout) == 0);
  rig.run_ms(80);
  CHECK((rig.last.status & status::kCommandTimeout) != 0);
  CHECK((rig.last.status & status::kMotorsEnabled) == 0);
  rig.run_ms(1000);
  CHECK(base.target.left_rad_s == 0.0 && base.target.right_rad_s == 0.0);
  CHECK(!base.target.enable);

  // A new command starts it again.
  rig.run_ms(1000, &c);
  CHECK(base.target.left_rad_s > 3.0);
  CHECK((rig.last.status & status::kCommandTimeout) == 0);
}

void test_timeout_before_first_command() {
  ScriptedBase base;
  Rig rig(base);
  rig.run_ms(100);
  CHECK((rig.last.status & status::kCommandTimeout) != 0);
  CHECK_EQ(rig.last.command_seq, 0);
}

void test_acceleration_limit() {
  ScriptedBase base;
  Rig rig(base);
  const Command c = drive(500, 0);
  double previous = 0.0;
  double biggest = 0.0;
  for (int i = 0; i < 1500; ++i) {
    rig.run_ms(1, &c);
    biggest = std::fmax(biggest, std::fabs(base.target.left_rad_s - previous));
    previous = base.target.left_rad_s;
  }
  CHECK(biggest <= kMaxWheelAccel * 0.001 + 1e-9);  // never faster than the limit per step
  CHECK(std::fabs(previous - 500 / 1000.0 / uet_amr::config::kWheelRadiusM) < 1e-3);  // gets there

  // Braking is limited too, but harder.
  const Command stop = drive(0, 0);
  rig.run_ms(5, &stop);
  const double before = base.target.left_rad_s;
  rig.run_ms(100, &stop);
  CHECK(before - base.target.left_rad_s <= kMaxWheelDecel * 0.1 + 1e-9);
  CHECK(before - base.target.left_rad_s > kMaxWheelAccel * 0.1);
}

// Both wheels of a command, as the gateway will ask for them.
void wheels_of(const Command& c, double& left, double& right) {
  uet_amr::robot::to_wheels({c.linear_mm_s, c.angular_mrad_s}, left, right);
}

// While ramping the two wheels keep the ratio of their goals, so the robot keeps its curve.
void test_ramp_keeps_the_curve() {
  ScriptedBase base;
  Rig rig(base);
  const Command arc = drive(400, 1000);
  double goal_l = 0.0, goal_r = 0.0;
  wheels_of(arc, goal_l, goal_r);

  auto ratio_ok = [&] {
    const double l = base.target.left_rad_s, r = base.target.right_rad_s;
    return std::fabs(l * goal_r - r * goal_l) < 1e-6;
  };
  bool from_rest = true;
  for (int i = 0; i < 2000; ++i) {
    rig.run_ms(1, &arc);
    from_rest = from_rest && ratio_ok();
  }
  CHECK(from_rest);
  CHECK(std::fabs(base.target.left_rad_s - goal_l) < 1e-6);

  // Stopping: the same ratio all the way down, and both wheels arrive at zero on the same step.
  bool stopping = true;
  int left_zero_at = -1, right_zero_at = -1;
  for (int i = 0; i < 3000; ++i) {
    rig.run_ms(1);
    stopping = stopping && ratio_ok();
    if (left_zero_at < 0 && base.target.left_rad_s == 0.0) {
      left_zero_at = i;
    }
    if (right_zero_at < 0 && base.target.right_rad_s == 0.0) {
      right_zero_at = i;
    }
  }
  CHECK(stopping);
  CHECK(left_zero_at > 0);
  CHECK_EQ(left_zero_at, right_zero_at);
}

// Wheels commanded freely: one reverses while the other keeps its speed, or they swap speeds.
void test_ramp_with_independent_wheels() {
  ScriptedBase base;
  Rig rig(base);
  const Command forward = drive(300, 0);
  rig.run_ms(1500, &forward);
  const double held = base.target.right_rad_s;

  // Left reverses, right stays: right must not move, and left obeys its limits per step.
  double goal_l = 0.0, goal_r = 0.0;
  const Command pivot = drive(0, 1333);
  wheels_of(pivot, goal_l, goal_r);
  CHECK(goal_l < 0.0 && goal_r > 0.0);
  double previous = base.target.left_rad_s;
  bool limits_kept = true, right_still = true;
  for (int i = 0; i < 2000; ++i) {
    rig.run_ms(1, &pivot);
    const double step = base.target.left_rad_s - previous;
    limits_kept = limits_kept && step >= -kMaxWheelDecel * 0.001 - 1e-9 &&
                  step <= kMaxWheelAccel * 0.001 + 1e-9;
    right_still = right_still && std::fabs(base.target.right_rad_s - held) < 0.02;
    previous = base.target.left_rad_s;
  }
  CHECK(limits_kept);
  CHECK(right_still);
  CHECK(std::fabs(base.target.left_rad_s - goal_l) < 1e-6);

  // Swap the two speeds: one wheel slows while the other speeds up. Neither overshoots, and they
  // arrive together.
  const Command a = drive(250, 300);
  const Command b = drive(250, -300);
  double al = 0.0, ar = 0.0, bl = 0.0, br = 0.0;
  wheels_of(a, al, ar);
  wheels_of(b, bl, br);
  rig.run_ms(3000, &a);
  int left_at = -1, right_at = -1;
  bool overshoot = false;
  for (int i = 0; i < 3000; ++i) {
    rig.run_ms(1, &b);
    overshoot = overshoot || base.target.left_rad_s < std::fmin(al, bl) - 1e-9 ||
                base.target.right_rad_s > std::fmax(ar, br) + 1e-9;
    if (left_at < 0 && std::fabs(base.target.left_rad_s - bl) < 1e-9) {
      left_at = i;
    }
    if (right_at < 0 && std::fabs(base.target.right_rad_s - br) < 1e-9) {
      right_at = i;
    }
  }
  CHECK(!overshoot);
  CHECK(left_at > 0);
  CHECK_EQ(left_at, right_at);
}

// The ramp reaching zero is not the wheels stopped: they are held until they have.
void test_hold_until_stopped() {
  ScriptedBase base;
  Rig rig(base);
  const Command c = drive(300, 0);
  rig.run_ms(1000, &c);
  base.sample.left_speed_mrad_s = 3000;  // still rolling at 3 rad/s
  base.sample.right_speed_mrad_s = 3000;

  rig.run_ms(1000);  // commands stop; the ramp ends well within this
  CHECK(base.target.left_rad_s == 0.0 && base.target.right_rad_s == 0.0);
  CHECK(base.target.enable);  // held at speed 0, not released

  // Once they have stopped it lets go, but not before they have stayed slow for a moment.
  base.sample.left_speed_mrad_s = 0;
  base.sample.right_speed_mrad_s = 0;
  rig.run_ms(20);
  CHECK(base.target.enable);
  rig.run_ms(100);
  CHECK(!base.target.enable);
}

// A wheel that never slows (or a base that goes quiet) does not hold forever.
void test_hold_has_a_limit() {
  ScriptedBase base;
  Rig rig(base);
  const Command c = drive(300, 0);
  rig.run_ms(1000, &c);
  base.sample.left_speed_mrad_s = 3000;
  base.sample.right_speed_mrad_s = 3000;
  rig.run_ms(500);
  CHECK(base.target.enable);
  rig.run_ms(1500);
  CHECK(!base.target.enable);

  // Pushed by hand afterwards: no new hold, the wheels stay free.
  base.sample.left_speed_mrad_s = 3000;
  rig.run_ms(500);
  CHECK(!base.target.enable);

  // The base goes quiet while held: the time limit alone releases it.
  rig.run_ms(1000, &c);
  base.silent = true;
  rig.run_ms(500);
  CHECK(base.target.enable);
  rig.run_ms(1500);
  CHECK(!base.target.enable);
}

// E-stop and brake-hold already hold the wheels, so the hold must not get in their way.
void test_hold_yields_to_estop_and_brake() {
  ScriptedBase base;
  Rig rig(base);
  const Command c = drive(300, 0);
  rig.run_ms(1000, &c);
  base.sample.left_speed_mrad_s = 3000;
  base.sample.right_speed_mrad_s = 3000;
  rig.run_ms(500);  // ramp done, holding
  CHECK(base.target.enable);
  rig.send(drive(0, 0, flag::kEnable | flag::kEstop));
  rig.run_ms(5);
  CHECK(!base.target.enable);
  CHECK(base.target.brake_hold);

  ScriptedBase other;
  Rig braked(other);
  braked.run_ms(1000, &c);
  other.sample.left_speed_mrad_s = 3000;
  braked.send(drive(0, 0, flag::kEnable | flag::kBrakeHold));  // the last command, then silence
  braked.run_ms(1000);
  CHECK(!other.target.enable);  // goes straight to the brake, no hold first
  CHECK(other.target.brake_hold);
}

void test_estop_latches() {
  ScriptedBase base;
  Rig rig(base);
  const Command go = drive(300, 0);
  rig.run_ms(1000, &go);
  CHECK(base.target.left_rad_s > 3.0);

  // E-stop: at once, with the brake on, and it stays after the flag goes.
  rig.send(drive(300, 0, flag::kEnable | flag::kEstop));
  rig.run_ms(15);
  CHECK(base.target.left_rad_s == 0.0 && base.target.right_rad_s == 0.0);
  CHECK(base.target.brake_hold);
  CHECK((rig.last.status & status::kEstop) != 0);
  rig.run_ms(500, &go);
  CHECK(base.target.left_rad_s == 0.0);
  CHECK((rig.last.status & status::kEstop) != 0);

  // Clear-fault lifts it, on the 0 -> 1 edge only.
  rig.send(drive(300, 0, flag::kEnable | flag::kClearFault));
  rig.run_ms(15);
  CHECK((rig.last.status & status::kEstop) == 0);
  CHECK_EQ(base.clears, 1);
  const Command held = drive(300, 0, flag::kEnable | flag::kClearFault);
  rig.run_ms(300, &held);
  CHECK_EQ(base.clears, 1);  // holding the bit does nothing more
  CHECK(base.target.left_rad_s > 0.1);
}

void test_estop_wins_over_clear() {
  ScriptedBase base;
  Rig rig(base);
  rig.send(drive(0, 0, flag::kEnable | flag::kEstop | flag::kClearFault));
  rig.run_ms(15);
  CHECK((rig.last.status & status::kEstop) != 0);

  // Held clear-fault with the e-stop gone is not an edge, so it stays latched.
  const Command held = drive(0, 0, flag::kEnable | flag::kClearFault);
  rig.run_ms(100, &held);
  CHECK((rig.last.status & status::kEstop) != 0);
  rig.send(drive(0, 0, flag::kEnable));                      // clear bit down
  rig.send(drive(0, 0, flag::kEnable | flag::kClearFault));  // and up again: an edge
  rig.run_ms(15);
  CHECK((rig.last.status & status::kEstop) == 0);
}

void test_duplicates_and_late_frames_ignored() {
  ScriptedBase base;
  Rig rig(base);
  const Command first = drive(100, 0);
  rig.send(first);
  rig.run_ms(15);
  CHECK_EQ(rig.last.command_seq, 0);

  const Command second = drive(200, 0);
  rig.send(second);  // seq 1
  rig.run_ms(15);
  CHECK_EQ(rig.last.command_seq, 1);

  // The same sequence number again, and an older one: neither is applied.
  rig.tx_seq = 1;
  rig.send(drive(999, 0, flag::kEnable | flag::kEstop));
  rig.tx_seq = 0;
  rig.send(drive(999, 0, flag::kEnable | flag::kEstop));
  rig.run_ms(15);
  CHECK_EQ(rig.last.command_seq, 1);
  CHECK((rig.last.status & status::kEstop) == 0);
}

void test_lost_frames_are_fine() {
  ScriptedBase base;
  Rig rig(base);
  const Command c = drive(300, 0);
  for (int i = 0; i < 100; ++i) {
    rig.run_ms(10);
    if (i % 3 != 0) {
      rig.send(c);  // a third of the commands never arrive
    } else {
      ++rig.tx_seq;
    }
  }
  CHECK((rig.last.status & status::kCommandTimeout) == 0);
  CHECK(base.target.left_rad_s > 3.0);
}

void test_feedback_schedule() {
  ScriptedBase base;
  Rig rig(base);
  rig.run_ms(1000);
  CHECK(rig.count >= 99 && rig.count <= 101);  // 100 Hz, with no command arriving
  for (std::size_t i = 1; i < rig.frames.size(); ++i) {
    CHECK_EQ(static_cast<std::uint16_t>(rig.frames[i].seq - rig.frames[i - 1].seq), 1);
    const long gap = uet_amr::ts_diff(rig.frames[i].timestamp_us, rig.frames[i - 1].timestamp_us);
    CHECK(gap >= 9000 && gap <= 11000);
  }

  // After a long stall there is no burst to catch up.
  rig.count = 0;
  rig.now_us += 2000000;
  rig.run_ms(100);
  CHECK(rig.count <= 11);
}

void test_feedback_content() {
  ScriptedBase base;
  base.sample.left_speed_mrad_s = 1234;
  base.sample.right_speed_mrad_s = -567;
  base.sample.battery_mv = 36040;
  base.sample.battery_ma = 1200;
  base.sample.temperature_c = -5;
  base.sample.faults = status::kOvercurrent | status::kRightStalled;
  Rig rig(base);
  const Command c = drive(100, 0);
  rig.run_ms(100, &c);
  CHECK_EQ(rig.last.left_speed_mrad_s, 1234);
  CHECK_EQ(rig.last.right_speed_mrad_s, -567);
  CHECK_EQ(rig.last.battery_mv, 36040);
  CHECK_EQ(rig.last.battery_ma, 1200);
  CHECK_EQ(rig.last.temperature_c, -5);
  CHECK((rig.last.status & status::kOvercurrent) != 0);
  CHECK((rig.last.status & status::kRightStalled) != 0);
  CHECK((rig.last.status & status::kLeftStalled) == 0);

  // The timestamp is when the base measured (here: the step that built the frame).
  const long age = uet_amr::ts_diff(rig.now_us, rig.last_frame.timestamp_us);
  CHECK(age >= 0 && age < 10000);
}

void test_ticks_are_continuous() {
  ScriptedBase base;
  base.deltas_once = true;
  Rig rig(base);
  rig.run_ms(20);
  base.sample.left_tick_delta = 100;
  base.sample.right_tick_delta = -40;
  rig.run_ms(30);
  CHECK_EQ(rig.last.left_ticks, 100);
  CHECK_EQ(rig.last.right_ticks, -40);

  // The base restarts: it reports no movement, and the count does not jump.
  rig.run_ms(100);
  CHECK_EQ(rig.last.left_ticks, 100);
  CHECK_EQ(rig.last.right_ticks, -40);

  // The count wraps instead of overflowing.
  base.sample.left_tick_delta = INT32_MAX;
  rig.run_ms(20);
  base.sample.left_tick_delta = INT32_MAX;
  rig.run_ms(20);
  CHECK_EQ(rig.last.left_ticks, 100 - 2);  // 100 + 2 * (2^31 - 1) wrapped
}

void test_base_link_lost() {
  ScriptedBase base;
  Rig rig(base);
  rig.run_ms(100);
  CHECK((rig.last.status & status::kBaseLinkLost) == 0);
  base.silent = true;
  rig.run_ms(150);
  CHECK((rig.last.status & status::kBaseLinkLost) == 0);
  rig.run_ms(100);
  CHECK((rig.last.status & status::kBaseLinkLost) != 0);
  base.silent = false;
  rig.run_ms(20);
  CHECK((rig.last.status & status::kBaseLinkLost) == 0);
}

void test_base_link_lost_before_first_sample() {
  ScriptedBase base;
  base.silent = true;
  Rig rig(base);
  rig.run_ms(50);
  CHECK((rig.last.status & status::kBaseLinkLost) != 0);
}

void test_with_simulated_base() {
  SimulatedMotorBase base;
  Rig rig(base);
  const Command c = drive(300, 0);
  rig.run_ms(3000, &c);
  CHECK(std::fabs(rig.last.left_speed_mrad_s / 1000.0 -
                  300 / 1000.0 / uet_amr::config::kWheelRadiusM) < 0.05);
  CHECK(rig.last.left_ticks > 0 && rig.last.right_ticks > 0);
  CHECK_EQ(rig.last.left_ticks, rig.last.right_ticks);
}

// The 32-bit clock wraps every 71.6 min: after a long silence an old timestamp must not look
// recent. Steps through the whole silence, 1 s at a time and finely around the wrap.
void test_stale_command_after_clock_wrap() {
  ScriptedBase base;
  Rig rig(base);
  const Command c = drive(300, 0);
  rig.run_ms(1000, &c);
  CHECK(base.target.left_rad_s > 3.0);

  base.silent = true;
  const std::uint64_t period = 1ull << 32;
  std::uint64_t elapsed = rig.now_us - rig.last_send_us;  // since the last command
  bool looked_alive = false;
  while (elapsed < period + 300000) {
    const bool near_wrap = elapsed + 2000000 >= period - 300000;
    const std::uint32_t stride = near_wrap ? 10000 : 1000000;
    rig.advance_us(stride);
    elapsed += stride;
    if (elapsed > 300000) {  // well past both timeouts
      const bool command_ok = (rig.last.status & status::kCommandTimeout) == 0;
      const bool enabled = (rig.last.status & status::kMotorsEnabled) != 0;
      const bool base_ok = (rig.last.status & status::kBaseLinkLost) == 0;
      looked_alive = looked_alive || command_ok || enabled || base_ok;
    }
  }
  CHECK(!looked_alive);
  CHECK(base.target.left_rad_s == 0.0 && base.target.right_rad_s == 0.0);

  // New data brings it back, as it should.
  base.silent = false;
  rig.run_ms(1000, &c);
  CHECK((rig.last.status & status::kCommandTimeout) == 0);
  CHECK((rig.last.status & status::kBaseLinkLost) == 0);
  CHECK(base.target.left_rad_s > 3.0);
}

int main() {
  struct {
    const char* name;
    void (*run)();
  } tests[] = {
      {"command to wheel speeds", test_command_to_wheels},
      {"no enable flag, no motion", test_no_enable_flag},
      {"command timeout and resume", test_command_timeout},
      {"timeout before the first command", test_timeout_before_first_command},
      {"acceleration limits", test_acceleration_limit},
      {"ramp keeps the curve", test_ramp_keeps_the_curve},
      {"ramp with independent wheels", test_ramp_with_independent_wheels},
      {"held until the wheels have stopped", test_hold_until_stopped},
      {"the hold has a limit", test_hold_has_a_limit},
      {"the hold yields to e-stop and brake", test_hold_yields_to_estop_and_brake},
      {"e-stop latches, clear-fault edge", test_estop_latches},
      {"e-stop wins over clear-fault", test_estop_wins_over_clear},
      {"duplicate and late commands ignored", test_duplicates_and_late_frames_ignored},
      {"lost commands are tolerated", test_lost_frames_are_fine},
      {"feedback at 100 Hz", test_feedback_schedule},
      {"feedback content", test_feedback_content},
      {"ticks continuous across a base restart", test_ticks_are_continuous},
      {"base link lost", test_base_link_lost},
      {"base link lost before the first sample", test_base_link_lost_before_first_sample},
      {"against the simulated base", test_with_simulated_base},
      {"a stale command stays stale after the clock wraps", test_stale_command_after_clock_wrap},
      {"hover: ticks, wraps and gaps", test_hover_ticks},
      {"hover: speeds", test_hover_speeds},
      {"hover: garbage and corrupt frames", test_hover_garbage_is_ignored},
      {"hover: commands and modes", test_hover_commands},
      {"hover: frames never close together", test_hover_send_schedule},
      {"hover: controlled stop after a timeout", test_hover_controlled_stop},
      {"hover: int16 speeds both ways", test_hover_wide_speeds},
      {"hover: drop count", test_hover_drop_count},
      {"hover: a corrupt frame does not spike the ticks", test_hover_tick_spike},
      {"hover: counters out of range", test_hover_counter_range},
      {"hover: a real jump re-baselines", test_hover_real_jump},
      {"hard cap applies before the ramp", test_hard_cap_before_ramp},
  };
  int failed = 0;
  for (const auto& test : tests) {
    const int before = g_failures;
    test.run();
    const bool ok = g_failures == before;
    std::printf("%-4s %s\n", ok ? "ok" : "FAIL", test.name);
    failed += ok ? 0 : 1;
  }
  std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
  return failed == 0 ? 0 : 1;
}

/**
 * @file uet_amr_system.cpp
 * @brief ros2_control system interface for the UET AMR base.
 */

#include "uet_amr_hardware/uet_amr_system.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace uet_amr_hardware {

using hardware_interface::return_type;

namespace {
constexpr std::chrono::seconds kReopenPeriod{1};
constexpr std::chrono::seconds kDiagnosticsPeriod{1};

diagnostic_msgs::msg::KeyValue key_value(const std::string& key, const std::string& value) {
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  return kv;
}

// The names of the status flags that are set, for example "e-stop, overcurrent".
std::string describe_status(std::uint16_t status) {
  namespace flag = uet_amr::status;
  static const struct {
    std::uint16_t bit;
    const char* name;
  } kFlags[] = {
      {flag::kEstop, "e-stop"},
      {flag::kCommandTimeout, "command timeout"},
      {flag::kOvercurrent, "overcurrent"},
      {flag::kOvertemperature, "overtemperature"},
      {flag::kBatteryLow, "battery low"},
      {flag::kBaseLinkLost, "motor base link lost"},
      {flag::kLeftHallFault, "left hall fault"},
      {flag::kLeftStalled, "left stalled"},
      {flag::kRightHallFault, "right hall fault"},
      {flag::kRightStalled, "right stalled"},
  };
  std::string text;
  for (const auto& entry : kFlags) {
    if (status & entry.bit) {
      text += (text.empty() ? "" : ", ");
      text += entry.name;
    }
  }
  return text;
}

// Faults that need attention now; low battery and a command timeout are only warnings.
constexpr std::uint16_t kErrorFlags =
    uet_amr::status::kEstop | uet_amr::status::kOvercurrent | uet_amr::status::kOvertemperature |
    uet_amr::status::kBaseLinkLost | uet_amr::status::kLeftHallFault |
    uet_amr::status::kLeftStalled | uet_amr::status::kRightHallFault |
    uet_amr::status::kRightStalled;

std::string to_fixed(double value, int digits = 2) {
  std::ostringstream out;
  out.setf(std::ios::fixed);
  out.precision(digits);
  out << value;
  return out.str();
}
}  // namespace

std::string UetAmrSystem::parameter(const std::string& name, const std::string& fallback) const {
  const auto found = info_.hardware_parameters.find(name);
  return found == info_.hardware_parameters.end() ? fallback : found->second;
}

UetAmrSystem::CallbackReturn UetAmrSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  try {
    serial_port_ = parameter("serial_port", "/dev/amr_base");
    baud_rate_ = std::stoi(parameter("baud_rate", std::to_string(uet_amr::config::kBaudRate)));
    feedback_timeout_ = std::chrono::milliseconds(
        std::clamp(std::stoi(parameter("feedback_timeout_ms", "200")), 20, 5000));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "Bad hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  const std::string left = parameter("left_joint", "left_wheel_joint");
  const std::string right = parameter("right_joint", "right_wheel_joint");
  auto has_joint = [this](const std::string& name) {
    return std::any_of(
        info_.joints.begin(), info_.joints.end(),
        [&name](const hardware_interface::ComponentInfo& joint) { return joint.name == name; });
  };
  if (!has_joint(left) || !has_joint(right)) {
    RCLCPP_ERROR(get_logger(), "The URDF must have the joints '%s' and '%s' in this hardware block",
                 left.c_str(), right.c_str());
    return CallbackReturn::ERROR;
  }
  left_.position = left + "/position";
  left_.velocity = left + "/velocity";
  right_.position = right + "/position";
  right_.velocity = right + "/velocity";

  RCLCPP_INFO(get_logger(), "UET AMR hardware: port %s at %d baud", serial_port_.c_str(),
              baud_rate_);
  return CallbackReturn::SUCCESS;
}

UetAmrSystem::CallbackReturn UetAmrSystem::on_configure(const rclcpp_lifecycle::State&) {
  diagnostics_ =
      get_node()->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  const auto now = Clock::now();
  next_open_attempt_ = now;
  next_diagnostics_ = now;
  try_open(now);  // a missing device is not an error here: read() keeps trying
  return CallbackReturn::SUCCESS;
}

UetAmrSystem::CallbackReturn UetAmrSystem::on_activate(const rclcpp_lifecycle::State&) {
  for (const Wheel* wheel : {&left_, &right_}) {
    set_command(wheel->velocity, 0.0);
    set_state(wheel->position, wheel->angle_rad);
    set_state(wheel->velocity, 0.0);
  }
  reset_baseline();
  return CallbackReturn::SUCCESS;
}

UetAmrSystem::CallbackReturn UetAmrSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  // Tell the ESP32 to stop now, instead of letting it find out from the silence.
  if (link_.is_open()) {
    link_.send(uet_amr::Command(), Clock::now());  // zero velocity, motors not enabled
  }
  return CallbackReturn::SUCCESS;
}

UetAmrSystem::CallbackReturn UetAmrSystem::on_cleanup(const rclcpp_lifecycle::State&) {
  link_.close();
  diagnostics_.reset();
  return CallbackReturn::SUCCESS;
}

void UetAmrSystem::try_open(Clock::time_point now) {
  if (now < next_open_attempt_) {
    return;
  }
  next_open_attempt_ = now + kReopenPeriod;

  std::string error;
  if (link_.open(serial_port_, baud_rate_, error)) {
    RCLCPP_INFO(get_logger(), "Opened %s", serial_port_.c_str());
    reset_baseline();
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s (will keep trying)", error.c_str());
  }
}

// Forget the last tick counts: the next feedback becomes the new starting point, not a jump.
void UetAmrSystem::reset_baseline() {
  have_baseline_ = false;
  seen_count_ = link_.feedback_count();
}

// Add the ticks since the last feedback to the wheel angle. The subtraction goes through uint32 so
// a wrapped counter still gives the right difference.
void UetAmrSystem::advance(Wheel& wheel, std::int32_t ticks, bool rebaseline) {
  if (!rebaseline) {
    const auto delta = static_cast<std::int32_t>(static_cast<std::uint32_t>(ticks) -
                                                 static_cast<std::uint32_t>(wheel.last_ticks));
    wheel.angle_rad += delta * uet_amr::robot::kRadPerTick;
  }
  wheel.last_ticks = ticks;
}

void UetAmrSystem::update_joint_states(Clock::time_point now) {
  const auto& feedback = link_.feedback();
  feedback_fresh_ = feedback.has_value() && (now - link_.feedback_time()) <= feedback_timeout_;

  if (!feedback_fresh_) {
    // Lost the ESP32: hold the position and report standing still, so odometry does not run on.
    set_state(left_.velocity, 0.0);
    set_state(right_.velocity, 0.0);
    have_baseline_ = false;
    return;
  }

  const bool rebaseline = !have_baseline_ || seen_epoch_ != link_.feedback_epoch();
  if (rebaseline || seen_count_ != link_.feedback_count()) {
    advance(left_, feedback->left_ticks, rebaseline);
    advance(right_, feedback->right_ticks, rebaseline);
  }
  seen_epoch_ = link_.feedback_epoch();
  seen_count_ = link_.feedback_count();
  have_baseline_ = true;

  set_state(left_.position, left_.angle_rad);
  set_state(right_.position, right_.angle_rad);
  set_state(left_.velocity, feedback->left_speed_mrad_s / 1000.0);
  set_state(right_.velocity, feedback->right_speed_mrad_s / 1000.0);
}

return_type UetAmrSystem::read(const rclcpp::Time&, const rclcpp::Duration&) {
  const auto now = Clock::now();

  if (!link_.is_open()) {
    try_open(now);
  } else if (!link_.poll(now)) {
    RCLCPP_WARN(get_logger(), "Lost %s; will reopen it", serial_port_.c_str());
    link_.close();
    next_open_attempt_ = now + kReopenPeriod;
  }

  update_joint_states(now);
  publish_diagnostics(now);
  return return_type::OK;
}

return_type UetAmrSystem::write(const rclcpp::Time&, const rclcpp::Duration&) {
  if (!link_.is_open()) {
    return return_type::OK;
  }

  auto wheel_command = [this](const std::string& name) {
    const double value = get_command<double>(name);
    return std::isfinite(value) ? value : 0.0;
  };
  const auto body =
      uet_amr::robot::to_body(wheel_command(left_.velocity), wheel_command(right_.velocity));

  uet_amr::Command command;
  command.linear_mm_s = body.linear_mm_s;
  command.angular_mrad_s = body.angular_mrad_s;
  command.flags = uet_amr::command_flag::kEnable;
  if (!link_.send(command, Clock::now())) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Could not write to %s",
                         serial_port_.c_str());
  }
  return return_type::OK;
}

void UetAmrSystem::publish_diagnostics(Clock::time_point now) {
  if (!diagnostics_ || now < next_diagnostics_) {
    return;
  }
  next_diagnostics_ = now + kDiagnosticsPeriod;

  using diagnostic_msgs::msg::DiagnosticStatus;
  DiagnosticStatus status;
  status.name = "uet_amr_hardware: ESP32 link";
  status.hardware_id = serial_port_;
  const std::uint16_t flags = link_.feedback().has_value() ? link_.feedback()->status : 0;
  if (!link_.is_open()) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "serial port not open";
  } else if (!feedback_fresh_) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "no feedback from the ESP32";
  } else if (flags & kErrorFlags) {
    status.level = DiagnosticStatus::ERROR;
    status.message = describe_status(flags);
  } else if (flags & (uet_amr::status::kBatteryLow | uet_amr::status::kCommandTimeout)) {
    status.level = DiagnosticStatus::WARN;
    status.message = describe_status(flags);
  } else if (link_.stats().crc_errors > 0 || link_.stats().seq_lost > 0) {
    status.level = DiagnosticStatus::OK;
    status.message = "connected (some frames were damaged or lost since start)";
  } else {
    status.level = DiagnosticStatus::OK;
    status.message = "connected";
  }

  const auto& stats = link_.stats();
  const double age_ms =
      link_.feedback().has_value()
          ? std::chrono::duration<double, std::milli>(now - link_.feedback_time()).count()
          : -1.0;
  status.values.push_back(key_value("feedback_age_ms", to_fixed(age_ms, 1)));
  status.values.push_back(key_value("frames_sent", std::to_string(link_.frames_sent())));
  status.values.push_back(key_value("frames_received", std::to_string(stats.frames_valid)));
  status.values.push_back(key_value("frames_corrupt", std::to_string(stats.crc_errors)));
  status.values.push_back(key_value("frames_lost", std::to_string(stats.seq_lost)));
  status.values.push_back(key_value("frames_duplicate", std::to_string(stats.duplicates)));
  status.values.push_back(key_value("round_trip_ms", to_fixed(link_.round_trip_us() / 1000.0, 2)));
  status.values.push_back(
      key_value("round_trip_max_ms", to_fixed(link_.max_round_trip_us() / 1000.0, 2)));
  if (feedback_fresh_) {
    const auto& feedback = *link_.feedback();
    status.values.push_back(key_value("battery_V", to_fixed(feedback.battery_mv / 1000.0)));
    status.values.push_back(key_value("current_A", to_fixed(feedback.battery_ma / 1000.0)));
    status.values.push_back(key_value("temperature_C", std::to_string(feedback.temperature_c)));
    status.values.push_back(key_value("status", describe_status(flags)));
  }

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = get_clock()->now();
  array.status.push_back(status);
  diagnostics_->publish(array);
}

}  // namespace uet_amr_hardware

PLUGINLIB_EXPORT_CLASS(uet_amr_hardware::UetAmrSystem, hardware_interface::SystemInterface)

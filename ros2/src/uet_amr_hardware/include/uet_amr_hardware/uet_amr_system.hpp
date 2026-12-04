/**
 * @file uet_amr_system.hpp
 * @brief ros2_control system interface for the UET AMR base, talking to the ESP32 gateway.
 *
 * Two wheel joints, each with a velocity command and position and velocity states. Parameters (all
 * optional) in the <hardware> block of the URDF:
 *   serial_port         /dev/esp32
 *   baud_rate           common/config.yaml
 *   command_timeout_ms  100    how long the ESP32 may keep running a command that is not renewed
 *   feedback_timeout_ms 200    feedback older than this is treated as lost
 *   left_joint          left_wheel_joint
 *   right_joint         right_wheel_joint
 */

#ifndef UET_AMR_HARDWARE__UET_AMR_SYSTEM_HPP_
#define UET_AMR_HARDWARE__UET_AMR_SYSTEM_HPP_

#include <chrono>
#include <cstdint>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/publisher.hpp"
#include "uet_amr_hardware/link.hpp"

namespace uet_amr_hardware {

class UetAmrSystem : public hardware_interface::SystemInterface {
 public:
  CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams& params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;

 private:
  using Clock = Link::Clock;

  std::string parameter(const std::string& name, const std::string& fallback) const;
  void try_open(Clock::time_point now);
  void update_joint_states(Clock::time_point now);
  void publish_diagnostics(Clock::time_point now);

  Link link_;
  std::string serial_port_;
  int baud_rate_ = uet_amr::config::kBaudRate;
  std::uint16_t command_timeout_ms_ = 100;
  std::chrono::milliseconds feedback_timeout_{200};

  // One driven wheel. The velocity interface name is shared by its state and its command.
  struct Wheel {
    std::string position;  // "<joint>/position"
    std::string velocity;  // "<joint>/velocity"
    double angle_rad = 0.0;
    std::int32_t last_ticks = 0;
  };
  void advance(Wheel& wheel, std::int32_t ticks, bool rebaseline);
  void reset_baseline();

  Wheel left_;
  Wheel right_;
  std::uint32_t seen_epoch_ = 0;
  std::uint64_t seen_count_ = 0;
  bool have_baseline_ = false;
  bool feedback_fresh_ = false;

  Clock::time_point next_open_attempt_{};
  Clock::time_point next_diagnostics_{};
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
};

}  // namespace uet_amr_hardware

#endif  // UET_AMR_HARDWARE__UET_AMR_SYSTEM_HPP_

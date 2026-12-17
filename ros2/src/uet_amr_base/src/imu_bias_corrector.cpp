/**
 * @file imu_bias_corrector.cpp
 * @brief Removes the gyro's at-rest bias from the IMU stream before the EKF integrates it.
 *
 * The D435i gyro does not read zero at rest, and the EKF integrates that into heading drift. The
 * bias of each axis is estimated with a slow low-pass filter, only while the robot is known to be
 * still: fresh wheel odometry reports no motion and the gyro itself is quiet. It is frozen whenever
 * the robot moves (or the wheels spin, which odometry reports as motion), so rotation is not
 * learned as bias.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

class ImuBiasCorrector : public rclcpp::Node {
 public:
  ImuBiasCorrector() : Node("imu_bias_corrector") {
    const auto imu_in = declare_parameter<std::string>("imu_in", "camera/camera/imu");
    const auto imu_out = declare_parameter<std::string>("imu_out", "imu/corrected");
    const auto odom_topic =
        declare_parameter<std::string>("odom_topic", "diff_drive_controller/odom");
    still_lin_ = declare_parameter<double>("still_lin_mps", 0.003);    // wheel odometry below these
    still_ang_ = declare_parameter<double>("still_ang_rps", 0.004);    // speeds counts as still
    odom_timeout_ = declare_parameter<double>("odom_timeout_s", 0.5);  // older: assume moving
    hold_ = declare_parameter<double>("still_hold_s", 1.0);      // still this long before learning
    quiet_ = declare_parameter<double>("gyro_quiet_rps", 0.02);  // reject samples that show motion
    tau_ = declare_parameter<double>("tau_s", 8.0);              // bias low-pass time constant
    seed_s_ = declare_parameter<double>("initial_bias_s", 2.0);  // first still time seeds the bias

    pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_out, rclcpp::SensorDataQoS());
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_in, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { onImu(*msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { onOdom(*msg); });
    RCLCPP_INFO(get_logger(), "IMU bias corrector: %s -> %s", imu_in.c_str(), imu_out.c_str());
  }

 private:
  double nowSec() {
    return get_clock()->now().nanoseconds() * 1e-9;
  }

  bool odomIsFresh(double now) const {
    return last_odom_ && now - *last_odom_ <= odom_timeout_;
  }

  void onOdom(const nav_msgs::msg::Odometry& msg) {
    const double now = nowSec();
    if (!odomIsFresh(now)) {
      still_since_.reset();  // nothing is known about the gap
    }
    last_odom_ = now;
    const double v = std::abs(msg.twist.twist.linear.x);
    const double w = std::abs(msg.twist.twist.angular.z);
    if (v >= still_lin_ || w >= still_ang_) {
      still_since_.reset();
    } else if (!still_since_) {
      still_since_ = now;
    }
  }

  void onImu(const sensor_msgs::msg::Imu& msg) {
    const double now = nowSec();
    const double dt = last_imu_ ? std::min(now - *last_imu_, 0.1) : 0.0;
    last_imu_ = now;
    const std::array<double, 3> g{msg.angular_velocity.x, msg.angular_velocity.y,
                                  msg.angular_velocity.z};

    bool quiet = true;
    for (size_t i = 0; i < 3; ++i) {
      quiet = quiet && std::abs(g[i] - bias_[i]) < quiet_;
    }
    const bool still = odomIsFresh(now) && still_since_ && now - *still_since_ >= hold_ && quiet;
    if (still && dt > 0.0) {
      double a;
      if (seeded_time_ < seed_s_) {  // fast start: running mean over the first seconds of stillness
        seeded_time_ += dt;
        a = dt / std::max(seeded_time_, dt);
      } else {
        a = dt / tau_;
      }
      for (size_t i = 0; i < 3; ++i) {
        bias_[i] += a * (g[i] - bias_[i]);
      }
      if (now - last_log_ > 20.0) {
        last_log_ = now;
        RCLCPP_INFO(get_logger(), "gyro bias (rad/s): x=%.5f y=%.5f z=%.5f", bias_[0], bias_[1],
                    bias_[2]);
      }
    }

    auto out = std::make_unique<sensor_msgs::msg::Imu>(msg);
    out->angular_velocity.x = g[0] - bias_[0];
    out->angular_velocity.y = g[1] - bias_[1];
    out->angular_velocity.z = g[2] - bias_[2];
    pub_->publish(std::move(out));
  }

  double still_lin_, still_ang_, odom_timeout_, hold_, quiet_, tau_, seed_s_;
  std::array<double, 3> bias_{0.0, 0.0, 0.0};
  std::optional<double> still_since_;
  std::optional<double> last_odom_;
  std::optional<double> last_imu_;
  double seeded_time_{0.0};
  double last_log_{0.0};

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuBiasCorrector>());
  rclcpp::shutdown();
  return 0;
}

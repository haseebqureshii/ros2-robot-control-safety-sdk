// Copyright 2026 Robotics Project
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// cpp_control_node: ROS 2 wrapper around the pure C++ control core.
//
// Subscribes to the replayed `imu`/`odom` streams, applies a parameterized
// body-frame velocity target (`target_linear_x` / `target_angular_z`), runs
// the safety-limited control pipeline on a fixed-rate timer, and publishes
// `safety_status` + `control_command`. A SetSafetyMode service latches/clears
// safe stops.
//
// Concurrency: a MultiThreadedExecutor drives the timer and the service from
// separate MutuallyExclusive callback groups, so `mutex_` guards every touch of
// the shared sensor state and the pipeline. Ages and the control clock
// use std::chrono::steady_clock so a system-clock jump never fakes freshness.
//
// Parameters are validated up front and the node fails fast (exit 2) on bad
// values; the core's sanitization is a backstop for direct core users only.
#include <array>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <mutex>
#include <string>

#include "cpp_control_sdk/control.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_safety_msgs/msg/control_command.hpp"
#include "robot_safety_msgs/msg/safety_status.hpp"
#include "robot_safety_msgs/srv/set_safety_mode.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace cpp_control_sdk
{

using std::chrono::duration_cast;
using std::chrono::nanoseconds;
using std::chrono::steady_clock;

class ControlNode : public rclcpp::Node
{
public:
  using SetSafetyMode = robot_safety_msgs::srv::SetSafetyMode;

  explicit ControlNode(const rclcpp::NodeOptions & options)
  : Node("cpp_control_node", options)
  {
    config_ = read_config();

    // Timer and service in separate groups so a slow service call can never
    // starve the control loop; subscriptions stay in the default group.
    timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // Sensor streams are best-effort from the replay node; match its QoS.
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {on_imu(msg);});
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {on_odom(msg);});

    status_pub_ = create_publisher<robot_safety_msgs::msg::SafetyStatus>(
      "safety_status", rclcpp::SensorDataQoS());
    command_pub_ = create_publisher<robot_safety_msgs::msg::ControlCommand>(
      "control_command", rclcpp::SensorDataQoS());

    srv_set_mode_ = create_service<SetSafetyMode>(
      "set_safety_mode",
      [this](
        const std::shared_ptr<SetSafetyMode::Request> request,
        std::shared_ptr<SetSafetyMode::Response> response)
      {
        on_set_mode(request, response);
      },
      rclcpp::ServicesQoS(), service_group_);

    // Anchor ages at startup: a stream that never publishes reads as growing
    // old from t=0, which the state machine treats as stale/stop-stale.
    start_ = steady_clock::now();
    imu_stamp_ = start_;
    odom_stamp_ = start_;

    pipeline_ = std::make_unique<ControlPipeline>(config_);

    const nanoseconds period = duration_cast<nanoseconds>(
      std::chrono::duration<double>(1.0 / control_rate_hz_));
    control_timer_ = create_wall_timer(
      period, [this] {on_timer();}, timer_group_);
  }

private:
  // ---- Parameters ---------------------------------------------------------

  double declare_nonnegative(const std::string & name, double def)
  {
    const double v = declare_parameter<double>(name, def);
    if (!std::isfinite(v) || v < 0.0) {
      throw std::runtime_error("parameter '" + name + "' must be finite and >= 0, got " +
        std::to_string(v));
    }
    return v;
  }

  double declare_finite(const std::string & name, double def)
  {
    const double v = declare_parameter<double>(name, def);
    if (!std::isfinite(v)) {
      throw std::runtime_error("parameter '" + name + "' must be finite, got " +
        std::to_string(v));
    }
    return v;
  }

  ControlConfig read_config()
  {
    ControlConfig c;

    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 50.0);
    if (!std::isfinite(control_rate_hz_) || control_rate_hz_ <= 0.0) {
      throw std::runtime_error(
        "parameter 'control_rate_hz' must be finite and > 0, got " +
        std::to_string(control_rate_hz_));
    }
    target_linear_x_ = declare_finite("target_linear_x", 0.5);
    target_angular_z_ = declare_finite("target_angular_z", 0.0);

    c.safety.degraded_speed = declare_nonnegative("safety.degraded_speed", 1.0);
    c.safety.recover_speed = declare_nonnegative("safety.recover_speed", 0.8);
    c.safety.safe_stop_speed = declare_nonnegative("safety.safe_stop_speed", 2.0);
    c.safety.max_angular_rate = declare_nonnegative("safety.max_angular_rate", 2.0);
    c.safety.max_gyro_norm = declare_nonnegative("safety.max_gyro_norm", 5.0);
    c.safety.max_accel_norm = declare_nonnegative("safety.max_accel_norm", 30.0);
    c.safety.degraded_hold_time = declare_nonnegative("safety.degraded_hold_time", 1.0);
    c.safety.sensor_timeout = declare_nonnegative("safety.sensor_timeout", 0.5);
    c.safety.sensor_stop_timeout = declare_nonnegative("safety.sensor_stop_timeout", 1.5);

    c.nominal_linear_cap = declare_nonnegative("limits.nominal_linear_cap", 1.0);
    c.nominal_angular_cap = declare_nonnegative("limits.nominal_angular_cap", 2.0);
    c.nominal_linear_slew = declare_nonnegative("limits.nominal_linear_slew", 5.0);
    c.nominal_angular_slew = declare_nonnegative("limits.nominal_angular_slew", 10.0);
    c.degraded_linear_cap = declare_nonnegative("limits.degraded_linear_cap", 0.5);
    c.degraded_angular_cap = declare_nonnegative("limits.degraded_angular_cap", 1.0);
    c.degraded_linear_slew = declare_nonnegative("limits.degraded_linear_slew", 2.5);
    c.degraded_angular_slew = declare_nonnegative("limits.degraded_angular_slew", 5.0);
    c.stop_linear_decel = declare_nonnegative("stop.linear_decel", 2.5);
    c.stop_angular_decel = declare_nonnegative("stop.angular_decel", 5.0);
    return c;
  }

  // ---- Helpers ------------------------------------------------------------

  static double age(steady_clock::time_point now, steady_clock::time_point stamp)
  {
    return std::chrono::duration<double>(now - stamp).count();
  }

  static double norm3(double x, double y, double z)
  {
    return std::sqrt(x * x + y * y + z * z);
  }

  // Latest values with fresh ages. Caller must hold mutex_.
  SensorSample make_sample(steady_clock::time_point now) const
  {
    SensorSample s = sample_;
    s.imu_age = age(now, imu_stamp_);
    s.odom_age = age(now, odom_stamp_);
    return s;
  }

  // ---- Subscriptions ------------------------------------------------------

  void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg)
  {
    // Non-finite values pass through on purpose: the core treats garbage as a
    // hard (latching) violation, which is the safest interpretation.
    const double gyro = norm3(msg->angular_velocity.x, msg->angular_velocity.y,
      msg->angular_velocity.z);
    const double accel = norm3(msg->linear_acceleration.x, msg->linear_acceleration.y,
      msg->linear_acceleration.z);
    const steady_clock::time_point stamp = steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    sample_.gyro_norm = gyro;
    sample_.accel_norm = accel;  // gravity included, matching the threshold's unit
    imu_stamp_ = stamp;
  }

  void on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
  {
    const double speed = norm3(msg->twist.twist.linear.x, msg->twist.twist.linear.y,
      msg->twist.twist.linear.z);
    const double rate = norm3(msg->twist.twist.angular.x, msg->twist.twist.angular.y,
      msg->twist.twist.angular.z);
    const steady_clock::time_point stamp = steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    sample_.speed = speed;
    sample_.angular_rate = rate;
    odom_stamp_ = stamp;
  }

  // ---- Service ------------------------------------------------------------

  void on_set_mode(
    const std::shared_ptr<SetSafetyMode::Request> request,
    std::shared_ptr<SetSafetyMode::Response> response)
  {
    const steady_clock::time_point now = steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (request->mode == "SAFE_STOP") {
      pipeline_->safety().latch_safe_stop("operator requested safe stop");
      response->success = true;
      response->message.clear();
    } else if (request->mode == "NOMINAL" || request->mode == "DEGRADED") {
      // Both names mean "clear the latch"; recovery then runs through
      // DEGRADED via the normal hold-time path (see the srv comment).
      response->success = pipeline_->safety().try_clear_latch(make_sample(now), response->message);
    } else {
      response->success = false;
      response->message = "unknown mode '" + request->mode +
        "'; expected NOMINAL, DEGRADED, or SAFE_STOP";
    }
    response->current_state = safety_mode_name(pipeline_->safety().mode());
  }

  // ---- Control loop -------------------------------------------------------

  void on_timer()
  {
    const steady_clock::time_point now = steady_clock::now();
    ControlOutput out;
    double measured_speed = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double t = age(now, start_);  // monotonic control clock
      const SensorSample sample = make_sample(now);

      // Parameterized body-frame target; safety limiting happens downstream.
      const std::array<double, 3> lin = {target_linear_x_, 0.0, 0.0};
      const std::array<double, 3> ang = {0.0, 0.0, target_angular_z_};
      out = pipeline_->update(t, sample, lin, ang);
      measured_speed = sample.speed;
    }

    // Published every tick so consumers see fresh measured/commanded speeds.
    auto status = robot_safety_msgs::msg::SafetyStatus();
    status.header.stamp = now_ros();
    status.header.frame_id = "odom";
    status.state = safety_mode_name(out.mode);
    status.state_code = static_cast<std::uint8_t>(out.mode);
    status.limits_active = out.limits_active;
    status.reason = out.reason;
    status.measured_speed = measured_speed;
    status.commanded_speed = norm3(out.linear[0], out.linear[1], out.linear[2]);
    status_pub_->publish(status);

    auto command = robot_safety_msgs::msg::ControlCommand();
    command.header.stamp = status.header.stamp;
    command.header.frame_id = "body";
    command.linear.x = out.linear[0];
    command.linear.y = out.linear[1];
    command.linear.z = out.linear[2];
    command.angular.x = out.angular[0];
    command.angular.y = out.angular[1];
    command.angular.z = out.angular[2];
    command.state = safety_mode_name(out.mode);
    command.limits_active = out.limits_active;
    command_pub_->publish(command);

    if (out.mode_changed) {
      RCLCPP_INFO(
        get_logger(), "safety state -> %s%s%s",
        safety_mode_name(out.mode), out.reason.empty() ? "" : ": ", out.reason.c_str());
    }
  }

  rclcpp::Time now_ros() const {return this->get_clock()->now();}

  // ---- State --------------------------------------------------------------

  ControlConfig config_;
  double control_rate_hz_ = 50.0;
  double target_linear_x_ = 0.5;
  double target_angular_z_ = 0.0;

  std::mutex mutex_;  // guards sample_, stamps, and the pipeline
  SensorSample sample_;
  steady_clock::time_point start_;
  steady_clock::time_point imu_stamp_;
  steady_clock::time_point odom_stamp_;
  std::unique_ptr<ControlPipeline> pipeline_;

  rclcpp::CallbackGroup::SharedPtr timer_group_;
  rclcpp::CallbackGroup::SharedPtr service_group_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Publisher<robot_safety_msgs::msg::SafetyStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<robot_safety_msgs::msg::ControlCommand>::SharedPtr command_pub_;
  rclcpp::Service<SetSafetyMode>::SharedPtr srv_set_mode_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace cpp_control_sdk

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;
  try {
    auto node = std::make_shared<cpp_control_sdk::ControlNode>(rclcpp::NodeOptions());
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & e) {
    // Fail fast on invalid parameters/startup errors (exit 2, repo convention).
    RCLCPP_FATAL(rclcpp::get_logger("cpp_control_node"), "startup failed: %s", e.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::shutdown();
  return 0;
}

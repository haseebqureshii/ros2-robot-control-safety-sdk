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

// Coarse safety state machine: NOMINAL / DEGRADED / SAFE_STOP with hysteresis
// and latching semantics. Pure C++, no ROS dependencies.
//
// Clocks: `t` is a monotonic control clock in seconds supplied by the caller
// (the node uses the steady wall clock at evaluate time). It must be
// non-decreasing across calls. Sensor ages in SensorSample are seconds on the
// same clock.
#ifndef CPP_CONTROL_SDK__SAFETY_STATE_HPP_
#define CPP_CONTROL_SDK__SAFETY_STATE_HPP_

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace cpp_control_sdk
{

/// Coarse safety modes of the control stack.
enum class SafetyMode : std::uint8_t
{
  Nominal = 0,
  Degraded = 1,
  SafeStop = 2,
};

/// Name of a mode: "NOMINAL", "DEGRADED", or "SAFE_STOP".
const char * safety_mode_name(SafetyMode mode);

/// Thresholds that drive the state machine.
struct SafetyThresholds
{
  /// Speed (m/s) above which the machine enters DEGRADED.
  double degraded_speed = 1.0;
  /// Speed (m/s) below which DEGRADED may recover to NOMINAL (hysteresis band).
  double recover_speed = 0.8;
  /// Speed (m/s) above which the machine latches SAFE_STOP immediately.
  double safe_stop_speed = 2.0;
  /// Odometry angular speed (rad/s) above which the machine enters DEGRADED.
  double max_angular_rate = 2.0;
  /// IMU gyro norm (rad/s) above which the machine latches SAFE_STOP.
  double max_gyro_norm = 5.0;
  /// IMU accelerometer norm (m/s^2, gravity included) above which SAFE_STOP latches.
  double max_accel_norm = 30.0;
  /// Seconds the machine must stay violation-free and below `recover_speed`
  /// before DEGRADED returns to NOMINAL.
  double degraded_hold_time = 1.0;
  /// Seconds without IMU/odometry before the machine enters DEGRADED ("stale").
  double sensor_timeout = 0.5;
  /// Seconds without IMU/odometry before SAFE_STOP (auto-recovering, NOT latched).
  double sensor_stop_timeout = 1.5;
};

/// Latest observations fed into the state machine. Values are taken from the
/// most recent message of each sensor; ages are seconds since that message was
/// received (infinite when the sensor has never produced data).
/// Values from a sensor older than `sensor_timeout` are ignored (treated as
/// invalid) by the value checks; staleness itself is a violation.
struct SensorSample
{
  double speed = 0.0;          ///< m/s, linear speed magnitude from odometry.
  double angular_rate = 0.0;   ///< rad/s, angular speed magnitude from odometry.
  double gyro_norm = 0.0;      ///< rad/s, gyro magnitude from the IMU.
  double accel_norm = 0.0;     ///< m/s^2, accelerometer magnitude from the IMU.
  double imu_age = 0.0;
  double odom_age = 0.0;
};

/// Result of one state-machine evaluation.
struct SafetyDecision
{
  SafetyMode mode = SafetyMode::Nominal;
  bool changed = false;        ///< True when the mode changed on this step.
  bool latched = false;        ///< True while a latched SAFE_STOP is active.
  std::string reason;          ///< Explanation; empty while cleanly NOMINAL.
};

/// Hysteretic, latching safety state machine.
///
/// Transition rules:
///  - Hard violation (speed > safe_stop_speed, gyro/accel over limit, or any
///    non-finite sample value) => SAFE_STOP, latched. Latched stops are only
///    cleared via try_clear_latch() (the SetSafetyMode service).
///  - Sensor hard-stale (age > sensor_stop_timeout on IMU or odometry) =>
///    SAFE_STOP, NOT latched: it auto-recovers to DEGRADED when data returns.
///  - Soft violation (speed > degraded_speed, odom angular rate over limit, or
///    sensor stale beyond sensor_timeout) => DEGRADED.
///  - DEGRADED => NOMINAL only after the sample stays violation-free with
///    speed < recover_speed for at least degraded_hold_time seconds.
///  - Values from a stale sensor (age > sensor_timeout) never trigger value
///    violations, so frozen data cannot latch a stop.
class SafetyStateMachine
{
public:
  explicit SafetyStateMachine(const SafetyThresholds & thresholds);

  /// Advance one step. `t` in seconds, non-decreasing across calls.
  SafetyDecision update(double t, const SensorSample & sample);

  /// Latch a SAFE_STOP (operator request or hard violation).
  void latch_safe_stop(const std::string & reason);

  /// Attempt to clear a latched SAFE_STOP. Fails while a hard violation is
  /// active; on success the machine lands in DEGRADED and recovers to NOMINAL
  /// through the normal hold-time path. `message` explains a failure.
  bool try_clear_latch(const SensorSample & sample, std::string & message);

  SafetyMode mode() const {return mode_;}
  bool latched() const {return latched_;}
  const std::string & reason() const {return reason_;}
  const SafetyThresholds & thresholds() const {return thresholds_;}

  /// Reset to a clean, unlatched NOMINAL state.
  void reset();

private:
  // Returns true and fills `why` when a hard (latching) violation is active.
  bool hard_violation(const SensorSample & s, std::string & why) const;
  // Returns true and fills `why` when a soft (degrading) violation is active.
  bool soft_violation(const SensorSample & s, std::string & why) const;

  SafetyThresholds thresholds_;
  SafetyMode mode_ = SafetyMode::Nominal;
  bool latched_ = false;
  std::string reason_;
  double clear_since_ = -1.0;  ///< Control time when the recovery hold started.
};

}  // namespace cpp_control_sdk

#endif  // CPP_CONTROL_SDK__SAFETY_STATE_HPP_

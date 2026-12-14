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

#include "cpp_control_sdk/safety_state.hpp"

#include <algorithm>
#include <sstream>

namespace cpp_control_sdk
{

namespace
{

double sanitize_nonnegative(double v, double fallback)
{
  return (std::isfinite(v) && v >= 0.0) ? v : fallback;
}

bool all_finite(const SensorSample & s)
{
  return std::isfinite(s.speed) && std::isfinite(s.angular_rate) &&
         std::isfinite(s.gyro_norm) && std::isfinite(s.accel_norm);
}

std::string fmt(const std::string & what, double value, double limit)
{
  std::ostringstream os;
  os << what << " " << value << " exceeds limit " << limit;
  return os.str();
}

}  // namespace

const char * safety_mode_name(SafetyMode mode)
{
  switch (mode) {
    case SafetyMode::Nominal: return "NOMINAL";
    case SafetyMode::Degraded: return "DEGRADED";
    case SafetyMode::SafeStop: return "SAFE_STOP";
  }
  return "UNKNOWN";
}

SafetyStateMachine::SafetyStateMachine(const SafetyThresholds & thresholds)
: thresholds_(thresholds)
{
  // Sanitize ordering and reject NaN/negative values by falling back to the
  // struct defaults. Direct core users get safe behavior; the ROS node
  // validates parameters up front and fails fast instead.
  thresholds_.degraded_speed =
    sanitize_nonnegative(thresholds_.degraded_speed, 1.0);
  thresholds_.recover_speed = std::clamp(
    sanitize_nonnegative(thresholds_.recover_speed, 0.8),
    0.0, thresholds_.degraded_speed);
  thresholds_.safe_stop_speed = std::max(
    sanitize_nonnegative(thresholds_.safe_stop_speed, 2.0),
    thresholds_.degraded_speed);
  thresholds_.max_angular_rate =
    sanitize_nonnegative(thresholds_.max_angular_rate, 2.0);
  thresholds_.max_gyro_norm = sanitize_nonnegative(thresholds_.max_gyro_norm, 5.0);
  thresholds_.max_accel_norm = sanitize_nonnegative(thresholds_.max_accel_norm, 30.0);
  thresholds_.degraded_hold_time =
    sanitize_nonnegative(thresholds_.degraded_hold_time, 1.0);
  thresholds_.sensor_timeout = sanitize_nonnegative(thresholds_.sensor_timeout, 0.5);
  thresholds_.sensor_stop_timeout = std::max(
    sanitize_nonnegative(thresholds_.sensor_stop_timeout, 1.5),
    thresholds_.sensor_timeout);
}

bool SafetyStateMachine::hard_violation(const SensorSample & s, std::string & why) const
{
  // Garbage data is always a hard violation, regardless of staleness.
  if (!all_finite(s)) {
    why = "non-finite sensor value";
    return true;
  }
  // Value checks only run on fresh data, so frozen stale readings cannot latch.
  const bool odom_valid = s.odom_age <= thresholds_.sensor_timeout;
  const bool imu_valid = s.imu_age <= thresholds_.sensor_timeout;
  if (odom_valid && s.speed > thresholds_.safe_stop_speed) {
    why = fmt("speed", s.speed, thresholds_.safe_stop_speed);
    return true;
  }
  if (imu_valid && s.gyro_norm > thresholds_.max_gyro_norm) {
    why = fmt("gyro norm", s.gyro_norm, thresholds_.max_gyro_norm);
    return true;
  }
  if (imu_valid && s.accel_norm > thresholds_.max_accel_norm) {
    why = fmt("accel norm", s.accel_norm, thresholds_.max_accel_norm);
    return true;
  }
  return false;
}

bool SafetyStateMachine::soft_violation(const SensorSample & s, std::string & why) const
{
  if (!all_finite(s)) {
    return false;  // handled as a hard violation.
  }
  const bool odom_valid = s.odom_age <= thresholds_.sensor_timeout;
  if (odom_valid && s.speed > thresholds_.degraded_speed) {
    why = fmt("speed", s.speed, thresholds_.degraded_speed);
    return true;
  }
  if (odom_valid && s.angular_rate > thresholds_.max_angular_rate) {
    why = fmt("angular rate", s.angular_rate, thresholds_.max_angular_rate);
    return true;
  }
  const bool stale = !(s.imu_age <= thresholds_.sensor_timeout) ||
    !(s.odom_age <= thresholds_.sensor_timeout);
  if (stale) {
    std::ostringstream os;
    os << "sensor data stale (imu " << s.imu_age << " s, odom " << s.odom_age << " s old)";
    why = os.str();
    return true;
  }
  return false;
}

SafetyDecision SafetyStateMachine::update(double t, const SensorSample & sample)
{
  const SafetyMode before = mode_;

  std::string why;
  const bool hard = hard_violation(sample, why);
  const bool hard_stale = !(sample.imu_age <= thresholds_.sensor_stop_timeout) ||
    !(sample.odom_age <= thresholds_.sensor_stop_timeout);
  std::string soft_why;
  const bool soft = soft_violation(sample, soft_why);

  if (hard) {
    latch_safe_stop(why);
  } else if (latched_) {
    // Latched stop: stay put until explicitly cleared via try_clear_latch().
  } else if (hard_stale) {
    // Stale-sensor stop is NOT latched; it recovers automatically.
    mode_ = SafetyMode::SafeStop;
    reason_ = "sensor data stale beyond stop timeout";
    clear_since_ = -1.0;
  } else if (soft) {
    mode_ = SafetyMode::Degraded;
    reason_ = soft_why;
    clear_since_ = -1.0;
  } else {
    // Everything clear: recovery path with hysteresis + hold time.
    if (mode_ == SafetyMode::SafeStop) {
      mode_ = SafetyMode::Degraded;
      reason_ = "recovering after safe stop";
      clear_since_ = t;
    } else if (mode_ == SafetyMode::Degraded) {
      if (sample.speed < thresholds_.recover_speed) {
        if (clear_since_ < 0.0) {
          clear_since_ = t;
        }
        if (t - clear_since_ >= thresholds_.degraded_hold_time) {
          mode_ = SafetyMode::Nominal;
          reason_.clear();
          clear_since_ = -1.0;
        }
      } else {
        // Relapsed inside the hysteresis band: restart the hold timer.
        clear_since_ = -1.0;
      }
    }
  }

  SafetyDecision decision;
  decision.mode = mode_;
  decision.changed = (mode_ != before);
  decision.latched = latched_;
  decision.reason = reason_;
  return decision;
}

void SafetyStateMachine::latch_safe_stop(const std::string & reason)
{
  latched_ = true;
  mode_ = SafetyMode::SafeStop;
  reason_ = reason.empty() ? std::string("safe stop latched") : reason;
  clear_since_ = -1.0;
}

bool SafetyStateMachine::try_clear_latch(const SensorSample & sample, std::string & message)
{
  message.clear();
  if (!latched_) {
    message = "no latched safe stop";
    return true;
  }
  std::string why;
  if (hard_violation(sample, why)) {
    message = "cannot clear safe stop: " + why;
    return false;
  }
  latched_ = false;
  // Recover conservatively through DEGRADED; the normal hold-time path decides
  // when NOMINAL is reached.
  mode_ = SafetyMode::Degraded;
  reason_ = "recovering after safe stop";
  clear_since_ = -1.0;
  return true;
}

void SafetyStateMachine::reset()
{
  mode_ = SafetyMode::Nominal;
  latched_ = false;
  reason_.clear();
  clear_since_ = -1.0;
}

}  // namespace cpp_control_sdk

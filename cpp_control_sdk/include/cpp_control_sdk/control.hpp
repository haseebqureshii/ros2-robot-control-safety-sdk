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

// Control pipeline: safety state machine + per-mode slew/magnitude limiting,
// producing the outgoing body-frame velocity command. Pure C++, no ROS.
#ifndef CPP_CONTROL_SDK__CONTROL_HPP_
#define CPP_CONTROL_SDK__CONTROL_HPP_

#include <array>
#include <string>

#include "cpp_control_sdk/safety_state.hpp"
#include "cpp_control_sdk/slew_limiter.hpp"

namespace cpp_control_sdk
{

/// Full configuration of the control pipeline.
struct ControlConfig
{
  SafetyThresholds safety;

  // NOMINAL output limits.
  double nominal_linear_cap = 1.0;     ///< m/s command magnitude cap.
  double nominal_angular_cap = 2.0;    ///< rad/s command magnitude cap.
  double nominal_linear_slew = 5.0;    ///< m/s^2 per-axis slew limit.
  double nominal_angular_slew = 10.0;  ///< rad/s^2 per-axis slew limit.

  // DEGRADED output limits (stricter than NOMINAL).
  double degraded_linear_cap = 0.5;    ///< m/s
  double degraded_angular_cap = 1.0;   ///< rad/s
  double degraded_linear_slew = 2.5;   ///< m/s^2
  double degraded_angular_slew = 5.0;  ///< rad/s^2

  // SAFE_STOP ramp-to-zero deceleration (the command is slewed toward zero at
  // these rates instead of jumping to zero).
  double stop_linear_decel = 2.5;   ///< m/s^2
  double stop_angular_decel = 5.0;  ///< rad/s^2
};

/// One control step's result.
struct ControlOutput
{
  std::array<double, 3> linear{0.0, 0.0, 0.0};    ///< m/s, body frame.
  std::array<double, 3> angular{0.0, 0.0, 0.0};   ///< rad/s, body frame.
  SafetyMode mode = SafetyMode::Nominal;
  bool limits_active = false;
  bool mode_changed = false;
  std::string reason;
};

/// Safety-limited velocity command pipeline.
///
/// update() advances the safety state machine with `sample`, then slews the
/// command toward `target_linear`/`target_angular` under the limits of the
/// resulting mode. In SAFE_STOP the target is forced to zero and the ramp uses
/// the stop deceleration limits, so a stop decelerates smoothly. The internal
/// dt is derived from consecutive `t` values and clamped to [0, 0.5] s, so a
/// long gap produces a bounded step, and a non-increasing t (or the first
/// call) holds the previous output (cap re-applied only).
class ControlPipeline
{
public:
  explicit ControlPipeline(const ControlConfig & config);

  ControlOutput update(
    double t, const SensorSample & sample,
    const std::array<double, 3> & target_linear,
    const std::array<double, 3> & target_angular);

  const SafetyStateMachine & safety() const {return safety_;}
  SafetyStateMachine & safety() {return safety_;}
  const ControlConfig & config() const {return config_;}

private:
  ControlConfig config_;
  SafetyStateMachine safety_;
  SlewLimiter linear_;
  SlewLimiter angular_;
  double last_t_;  ///< NaN until the first update().
  bool initialized_ = false;
};

}  // namespace cpp_control_sdk

#endif  // CPP_CONTROL_SDK__CONTROL_HPP_

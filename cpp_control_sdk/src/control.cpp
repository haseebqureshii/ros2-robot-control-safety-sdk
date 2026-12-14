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

#include "cpp_control_sdk/control.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace cpp_control_sdk
{

namespace
{

constexpr double kMaxDt = 0.5;  ///< s; bounds the slew step after long gaps.
constexpr std::array<double, 3> kZero = {0.0, 0.0, 0.0};

}  // namespace

ControlPipeline::ControlPipeline(const ControlConfig & config)
: config_(config),
  safety_(config.safety),
  linear_(config.nominal_linear_slew, config.nominal_linear_cap),
  angular_(config.nominal_angular_slew, config.nominal_angular_cap),
  last_t_(std::numeric_limits<double>::quiet_NaN())
{
}

ControlOutput ControlPipeline::update(
  double t, const SensorSample & sample,
  const std::array<double, 3> & target_linear,
  const std::array<double, 3> & target_angular)
{
  if (!std::isfinite(t)) {
    t = 0.0;
  }
  double dt = 0.0;
  if (initialized_ && t > last_t_) {
    dt = std::min(t - last_t_, kMaxDt);
  }
  last_t_ = t;
  initialized_ = true;

  const SafetyDecision decision = safety_.update(t, sample);

  std::array<double, 3> linear_target = target_linear;
  std::array<double, 3> angular_target = target_angular;
  switch (decision.mode) {
    case SafetyMode::Nominal:
      linear_.set_limits(config_.nominal_linear_slew, config_.nominal_linear_cap);
      angular_.set_limits(config_.nominal_angular_slew, config_.nominal_angular_cap);
      break;
    case SafetyMode::Degraded:
      linear_.set_limits(config_.degraded_linear_slew, config_.degraded_linear_cap);
      angular_.set_limits(config_.degraded_angular_slew, config_.degraded_angular_cap);
      break;
    case SafetyMode::SafeStop:
      // Force the target to zero and ramp down at the stop deceleration, so
      // the machine decelerates smoothly instead of jumping to zero.
      linear_target = kZero;
      angular_target = kZero;
      linear_.set_limits(config_.stop_linear_decel, config_.nominal_linear_cap);
      angular_.set_limits(config_.stop_angular_decel, config_.nominal_angular_cap);
      break;
  }

  ControlOutput out;
  out.linear = linear_.step(dt, linear_target);
  out.angular = angular_.step(dt, angular_target);
  out.mode = decision.mode;
  out.mode_changed = decision.changed;
  out.reason = decision.reason;
  out.limits_active = linear_.limited() || angular_.limited() ||
    (decision.mode != SafetyMode::Nominal);
  return out;
}

}  // namespace cpp_control_sdk

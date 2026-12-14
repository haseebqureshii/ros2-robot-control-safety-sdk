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

// Per-axis slew-rate and magnitude limiter for a 3-vector command signal.
// Pure C++, no ROS dependencies.
#ifndef CPP_CONTROL_SDK__SLEW_LIMITER_HPP_
#define CPP_CONTROL_SDK__SLEW_LIMITER_HPP_

#include <array>
#include <cmath>

namespace cpp_control_sdk
{

/// Slew-rate and magnitude limiter for a 3-vector signal. Units are the
/// caller's: `slew_limit` is units/s^2 per axis, `magnitude_cap` caps the
/// Euclidean norm of the output.
///
/// Semantics of step():
///  - Each axis moves from its previous value toward the target by at most
///    `slew_limit * dt` (per-axis slew limiting).
///  - The magnitude cap is applied after the slew step, so the output never
///    exceeds the cap and approaches it smoothly.
///  - With dt <= 0 (or non-finite) the output HOLDS its previous value and the
///    cap is re-applied; the target is not passed through.
///  - Non-finite target components are rejected: that axis holds its previous
///    value and the step is flagged as limited.
///  - Non-finite or negative limits fall back to 1.0 at construction and keep
///    their previous value in set_limits().
class SlewLimiter
{
public:
  SlewLimiter(double slew_limit, double magnitude_cap);

  /// Replace the limits. Invalid values keep the current limit.
  void set_limits(double slew_limit, double magnitude_cap);

  double slew_limit() const {return slew_limit_;}
  double magnitude_cap() const {return magnitude_cap_;}

  /// One update step; returns the limited output. `dt` is seconds since the
  /// previous step (non-positive holds, see class comment).
  std::array<double, 3> step(double dt, const std::array<double, 3> & target);

  const std::array<double, 3> & last() const {return last_;}

  /// True when the most recent step() applied slew limiting, a magnitude cap,
  /// or rejected a non-finite target.
  bool limited() const {return limited_;}

  /// Reset internal state; the next step() starts from `value`.
  void reset(const std::array<double, 3> & value);

private:
  double slew_limit_;
  double magnitude_cap_;
  std::array<double, 3> last_ = {0.0, 0.0, 0.0};
  bool limited_ = false;
};

}  // namespace cpp_control_sdk

#endif  // CPP_CONTROL_SDK__SLEW_LIMITER_HPP_

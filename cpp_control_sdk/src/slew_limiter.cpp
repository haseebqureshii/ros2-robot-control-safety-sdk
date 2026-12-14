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

#include "cpp_control_sdk/slew_limiter.hpp"

#include <cstddef>

namespace cpp_control_sdk
{

namespace
{

double sanitize(double v, double fallback)
{
  return (std::isfinite(v) && v >= 0.0) ? v : fallback;
}

}  // namespace

SlewLimiter::SlewLimiter(double slew_limit, double magnitude_cap)
: slew_limit_(sanitize(slew_limit, 1.0)),
  magnitude_cap_(sanitize(magnitude_cap, 1.0))
{
}

void SlewLimiter::set_limits(double slew_limit, double magnitude_cap)
{
  slew_limit_ = sanitize(slew_limit, slew_limit_);
  magnitude_cap_ = sanitize(magnitude_cap, magnitude_cap_);
}

std::array<double, 3> SlewLimiter::step(double dt, const std::array<double, 3> & target)
{
  std::array<double, 3> out = last_;
  bool clipped = false;

  const double max_delta =
    (std::isfinite(dt) && dt > 0.0) ? slew_limit_ * dt : 0.0;

  for (std::size_t i = 0; i < 3; ++i) {
    const double t = target[i];
    if (!std::isfinite(t)) {
      // Reject garbage: hold the previous value on this axis.
      clipped = true;
      continue;
    }
    const double delta = t - last_[i];
    if (std::abs(delta) > max_delta) {
      out[i] = last_[i] + std::copysign(max_delta, delta);
      clipped = true;
    } else {
      out[i] = t;
    }
  }

  // Magnitude cap after the slew step: the output never exceeds the cap and
  // approaches it smoothly.
  const double norm = std::sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]);
  if (norm > magnitude_cap_ && norm > 0.0) {
    const double scale = magnitude_cap_ / norm;
    for (double & v : out) {
      v *= scale;
    }
    clipped = true;
  }

  last_ = out;
  limited_ = clipped;
  return out;
}

void SlewLimiter::reset(const std::array<double, 3> & value)
{
  for (std::size_t i = 0; i < 3; ++i) {
    last_[i] = std::isfinite(value[i]) ? value[i] : 0.0;
  }
  limited_ = false;
}

}  // namespace cpp_control_sdk

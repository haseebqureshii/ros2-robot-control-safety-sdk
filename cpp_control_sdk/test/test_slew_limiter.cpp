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

#include <gtest/gtest.h>
#include <cmath>
#include "cpp_control_sdk/slew_limiter.hpp"

namespace cpp_control_sdk
{

TEST(SlewLimiterTest, ZeroDtHold)
{
    const double slew_limit = 10.0;
    const double magnitude_cap = 100.0;
    SlewLimiter limiter(slew_limit, magnitude_cap);

    std::array<double, 3> target = {1.0, 1.0, 1.0};
    std::array<double, 3> output = limiter.step(0.0, target);

    // Output should hold previous value (initialized to 0.0) when dt <= 0
    EXPECT_EQ(output[0], 0.0);
    EXPECT_EQ(output[1], 0.0);
    EXPECT_EQ(output[2], 0.0);
    EXPECT_TRUE(limiter.limited());
}

TEST(SlewLimiterTest, SlewClamping)
{
    const double slew_limit = 5.0;  // units/s^2
    const double magnitude_cap = 100.0;
    SlewLimiter limiter(slew_limit, magnitude_cap);

    // Start from zero
    std::array<double, 3> target = {30.0, 0.0, 0.0};
    double dt = 1.0;  // 1 second

    std::array<double, 3> output = limiter.step(dt, target);

    // With slew_limit * dt = 5 * 1 = 5, output should be limited to 5.0
    EXPECT_DOUBLE_EQ(output[0], 5.0);
    EXPECT_EQ(output[1], 0.0);
    EXPECT_EQ(output[2], 0.0);
    EXPECT_TRUE(limiter.limited());
}

TEST(SlewLimiterTest, MagnitudeCap)
{
    const double slew_limit = 100.0;
    const double magnitude_cap = 10.0;
    SlewLimiter limiter(slew_limit, magnitude_cap);

    // Start from zero, target is [10, 10, 0] which has magnitude > cap
    std::array<double, 3> target = {10.0, 10.0, 0.0};  // magnitude = sqrt(200) ≈ 14.14 > 10
    double dt = 0.1;  // Enough time for slew, but cap will limit magnitude

    std::array<double, 3> output = limiter.step(dt, target);

    // Magnitude should be capped at 10.0
    double magnitude = std::sqrt(output[0] * output[0] + output[1] * output[1] + output[2] *
      output[2]);
    EXPECT_DOUBLE_EQ(magnitude, 10.0);
    EXPECT_TRUE(std::abs(output[0] - output[1]) < 1e-9);  // Should be balanced to reach cap
    EXPECT_TRUE(limiter.limited());
}

TEST(SlewLimiterTest, Reset)
{
    const double slew_limit = 5.0;
    const double magnitude_cap = 100.0;
    SlewLimiter limiter(slew_limit, magnitude_cap);

    std::array<double, 3> target = {50.0, 0.0, 0.0};
    double dt = 1.0;

    std::array<double, 3> output = limiter.step(dt, target);
    EXPECT_DOUBLE_EQ(output[0], 5.0);

    // Reset to different value
    std::array<double, 3> reset_value = {20.0, 20.0, 20.0};
    limiter.reset(reset_value);

    // After reset, step should start from reset value
    std::array<double, 3> output2 = limiter.step(dt, target);
    // Should move from 20 to at most 25.0
    EXPECT_DOUBLE_EQ(output2[0], 25.0);
    EXPECT_EQ(output2[1], 15.0);
    EXPECT_EQ(output2[2], 15.0);
}

TEST(SlewLimiterTest, LimitedFlag)
{
    const double slew_limit = 5.0;
    const double magnitude_cap = 100.0;
    SlewLimiter limiter(slew_limit, magnitude_cap);

    // Normal case, limited during slew
    std::array<double, 3> target = {50.0, 0.0, 0.0};
    double dt = 1.0;
    std::array<double, 3> output = limiter.step(dt, target);
    EXPECT_TRUE(limiter.limited());
}

TEST(SlewLimiterTest, NonFiniteTargetHold)
{
    const double slew_limit = 10.0;
    const double magnitude_cap = 100.0;
    SlewLimiter limiter(slew_limit, magnitude_cap);

    std::array<double, 3> target = {std::numeric_limits<double>::infinity(), 1.0, 1.0};
    std::array<double, 3> output = limiter.step(0.1, target);

    // X should hold previous value (0.0), Y and Z approach target
    EXPECT_EQ(output[0], 0.0);
    EXPECT_DOUBLE_EQ(output[1], 1.0);
    EXPECT_DOUBLE_EQ(output[2], 1.0);
    EXPECT_TRUE(limiter.limited());
}

}  // namespace cpp_control_sdk

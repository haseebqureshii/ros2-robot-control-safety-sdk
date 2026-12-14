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
#include "cpp_control_sdk/safety_state.hpp"


TEST(SafetyState, Construction) {
  cpp_control_sdk::SafetyThresholds t;
  EXPECT_NO_THROW(cpp_control_sdk::SafetyStateMachine state(t));
}

TEST(SafetyState, InitialNominal) {
  cpp_control_sdk::SafetyThresholds t;
  cpp_control_sdk::SafetyStateMachine state(t);
  cpp_control_sdk::SensorSample s;
  auto d = state.update(0.0, s);
  EXPECT_EQ(d.mode, cpp_control_sdk::SafetyMode::Nominal);
}

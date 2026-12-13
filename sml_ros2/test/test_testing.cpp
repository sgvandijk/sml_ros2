// Copyright 2026 Sander van Dijk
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

#include <gtest/gtest-spi.h>
#include <gtest/gtest.h>

#include "boost/sml.hpp"
#include "sml_ros2/testing.hpp"
#include "test_fsm.hpp"

namespace
{
using boost::sml::state;
using sml_ros2::expect_transitions;
using sml_ros2::step;
using namespace test_fsm;  // NOLINT(build/namespaces)

class ExpectTransitionsTest : public ::testing::Test
{
protected:
  Context context_;
  boost::sml::sm<Fsm> sm_{context_};
};

TEST_F(ExpectTransitionsTest, PassesWhenEveryStepReachesItsState)
{
  expect_transitions(sm_, step(Go{}, state<Moving>), step(Stop{}, state<Idle>));
}

TEST_F(ExpectTransitionsTest, MatchesStatesNestedInACompositeState)
{
  expect_transitions(sm_, step(Go{}, state<Driving>));
}

TEST_F(ExpectTransitionsTest, ReportsOnlyTheFirstStepThatEndsInTheWrongState)
{
  EXPECT_NONFATAL_FAILURE(
    expect_transitions(
      sm_, step(Go{}, state<Moving>), step(Ping{}, state<Idle>), step(Stop{}, state<Moving>)),
    "Step 2, Ping: expected Idle to be active, but the active states are [Moving, Driving]");
}

TEST_F(ExpectTransitionsTest, DoesNotRunTheStepsAfterAFailedOne)
{
  EXPECT_NONFATAL_FAILURE(
    expect_transitions(sm_, step(Ping{}, state<Moving>), step(Go{}, state<Moving>)), "Step 1");

  EXPECT_TRUE(sm_.is(state<Idle>));
}

TEST(ExpectTransitions, ReportsTheActiveStatesOfEveryRegion)
{
  auto robot = boost::sml::sm<Robot>{};

  EXPECT_NONFATAL_FAILURE(
    expect_transitions(robot, step(Go{}, state<Idle>)),
    "the active states are [Moving, Driving], [BatteryOk]");
}
}  // namespace

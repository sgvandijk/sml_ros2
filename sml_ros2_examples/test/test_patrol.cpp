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

#include <gtest/gtest.h>

#include <cstddef>
#include <string>
#include <vector>

#include "boost/sml.hpp"
#include "sml_ros2/testing.hpp"
#include "sml_ros2_examples/patrol.hpp"

namespace
{
using boost::sml::state;
using sml_ros2::expect_transitions;
using sml_ros2::step;
using namespace patrol;  // NOLINT(build/namespaces)

class FakeOutputs : public Outputs
{
public:
  void navigate_to_waypoint(std::size_t index) override
  {
    calls.push_back("waypoint " + std::to_string(index));
  }
  void navigate_to_charger() override { calls.push_back("charger"); }
  void stop_navigating() override { calls.push_back("stop"); }
  void enable_charger() override { calls.push_back("enable charger"); }
  void report_done() override { calls.push_back("done"); }
  void report_canceled() override { calls.push_back("canceled"); }
  void report_failed(Failure failure) override
  {
    calls.push_back(failure == Failure::Navigation ? "failed navigation" : "failed charging");
  }

  std::vector<std::string> calls;
};

class PatrolTest : public ::testing::Test
{
protected:
  FakeOutputs outputs_;
  Route route_;
  Levels levels_{0.2, 0.95};
  boost::sml::sm<Patrol> sm_{static_cast<Outputs &>(outputs_), route_, levels_};
};

TEST_F(PatrolTest, DrivesToTheFirstWaypointWhenAPatrolStarts)
{
  expect_transitions(sm_, step(PatrolRequested{3}, state<Driving>));

  EXPECT_EQ(outputs_.calls, (std::vector<std::string>{"waypoint 0"}));
}

TEST_F(PatrolTest, DrivesToEachWaypointInTurn)
{
  sm_.process_event(PatrolRequested{3});

  expect_transitions(
    sm_, step(NavigationSucceeded{}, state<Driving>), step(NavigationSucceeded{}, state<Driving>));

  EXPECT_EQ(outputs_.calls, (std::vector<std::string>{"waypoint 0", "waypoint 1", "waypoint 2"}));
}

TEST_F(PatrolTest, FinishesAtTheLastWaypoint)
{
  sm_.process_event(PatrolRequested{2});

  expect_transitions(
    sm_, step(NavigationSucceeded{}, state<Driving>), step(NavigationSucceeded{}, state<Idle>));

  EXPECT_EQ(outputs_.calls.back(), "done");
}

TEST_F(PatrolTest, IgnoresTheBatteryUntilItRunsLow)
{
  sm_.process_event(PatrolRequested{2});

  auto const handled = sm_.process_event(BatteryReading{0.5});

  EXPECT_FALSE(handled);
  EXPECT_TRUE(sm_.is<decltype(state<OnPatrol>)>(state<Driving>));
}

// With a single waypoint, so that arriving at the charger cannot be taken
// for reaching the last waypoint
TEST_F(PatrolTest, ChargesWhenLowAndThenCarriesOnToTheSameWaypoint)
{
  sm_.process_event(PatrolRequested{1});

  expect_transitions(
    sm_, step(BatteryReading{0.1}, state<ToCharger>), step(NavigationSucceeded{}, state<Charging>),
    step(BatteryReading{0.5}, state<Charging>), step(BatteryReading{0.97}, state<Driving>));

  EXPECT_EQ(
    outputs_.calls,
    (std::vector<std::string>{"waypoint 0", "charger", "enable charger", "waypoint 0"}));
}

TEST_F(PatrolTest, StopsNavigatingWhenCanceled)
{
  sm_.process_event(PatrolRequested{2});

  expect_transitions(sm_, step(PatrolCanceled{}, state<Idle>));

  EXPECT_EQ(outputs_.calls, (std::vector<std::string>{"waypoint 0", "stop", "canceled"}));
}

TEST_F(PatrolTest, FailsWhenNavigationFails)
{
  sm_.process_event(PatrolRequested{2});
  sm_.process_event(BatteryReading{0.1});

  expect_transitions(sm_, step(NavigationFailed{}, state<Idle>));

  EXPECT_EQ(outputs_.calls.back(), "failed navigation");
}

TEST_F(PatrolTest, FailsWhenTheChargerFails)
{
  sm_.process_event(PatrolRequested{2});
  sm_.process_event(BatteryReading{0.1});
  sm_.process_event(NavigationSucceeded{});

  expect_transitions(sm_, step(ChargerFailed{}, state<Idle>));

  EXPECT_EQ(outputs_.calls.back(), "failed charging");
}

TEST_F(PatrolTest, FailsWhenChargingTakesTooLong)
{
  sm_.process_event(PatrolRequested{2});
  sm_.process_event(BatteryReading{0.1});
  sm_.process_event(NavigationSucceeded{});

  expect_transitions(sm_, step(ChargingTimedOut{}, state<Idle>));

  EXPECT_EQ(outputs_.calls.back(), "failed charging");
}

TEST_F(PatrolTest, StartsANewPatrolAtItsFirstWaypointAfterCancelingOnTheWayToTheCharger)
{
  sm_.process_event(PatrolRequested{3});
  sm_.process_event(BatteryReading{0.1});
  sm_.process_event(PatrolCanceled{});

  expect_transitions(sm_, step(PatrolRequested{2}, state<Driving>));

  EXPECT_EQ(outputs_.calls.back(), "waypoint 0");
  EXPECT_EQ(route_.current, 0U);
}
}  // namespace

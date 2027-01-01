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

#include <string>
#include <type_traits>
#include <vector>

#include "boost/sml.hpp"
#include "sml_ros2/testing.hpp"
#include "sml_ros2_examples/recovery.hpp"

// Runs every scenario on both tables, as they must behave the same

namespace
{
using boost::sml::state;
using sml_ros2::expect_transitions;
using sml_ros2::step;
using namespace recovery;  // NOLINT(build/namespaces)

class FakeOutputs : public Outputs
{
public:
  void navigate() override { calls.push_back("navigate"); }
  void clear_costmap(Costmap costmap) override
  {
    calls.push_back(costmap == Costmap::Local ? "clear local" : "clear global");
  }
  void give_up() override { calls.push_back("give up"); }

  std::vector<std::string> calls;
};

template <class Table>
class RecoveryTest : public ::testing::Test
{
protected:
  FakeOutputs outputs_;
  Retries retries_{2};
  boost::sml::sm<Table> sm_{static_cast<Outputs &>(outputs_), retries_};
};

struct TableName
{
  template <class Table>
  static std::string GetName([[maybe_unused]] int index)
  {
    return std::is_same_v<Table, RecoveryWithStructs> ? "Structs" : "Lambdas";
  }
};

using Tables = ::testing::Types<RecoveryWithStructs, RecoveryWithLambdas>;
TYPED_TEST_SUITE(RecoveryTest, Tables, TableName);

TYPED_TEST(RecoveryTest, NavigatesToANewGoal)
{
  expect_transitions(this->sm_, step(GoalReceived{}, state<Navigating>));

  EXPECT_EQ(this->outputs_.calls, (std::vector<std::string>{"navigate"}));
}

TYPED_TEST(RecoveryTest, IsIdleOnceTheGoalIsReached)
{
  expect_transitions(
    this->sm_, step(GoalReceived{}, state<Navigating>), step(NavigationSucceeded{}, state<Idle>));
}

TYPED_TEST(RecoveryTest, ClearsTheLocalCostmapAndTriesAgainAfterTheFirstFailure)
{
  expect_transitions(
    this->sm_, step(GoalReceived{}, state<Navigating>), step(NavigationFailed{}, state<Recovering>),
    step(CostmapCleared{}, state<Navigating>));

  EXPECT_EQ(
    this->outputs_.calls, (std::vector<std::string>{"navigate", "clear local", "navigate"}));
}

TYPED_TEST(RecoveryTest, ClearsTheGlobalCostmapAfterLaterFailures)
{
  expect_transitions(
    this->sm_, step(GoalReceived{}, state<Navigating>), step(NavigationFailed{}, state<Recovering>),
    step(CostmapCleared{}, state<Navigating>), step(NavigationFailed{}, state<Recovering>));

  EXPECT_EQ(this->outputs_.calls.back(), "clear global");
}

TYPED_TEST(RecoveryTest, GivesUpOnceTheRetriesAreUsedUp)
{
  expect_transitions(
    this->sm_, step(GoalReceived{}, state<Navigating>), step(NavigationFailed{}, state<Recovering>),
    step(CostmapCleared{}, state<Navigating>), step(NavigationFailed{}, state<Recovering>),
    step(CostmapCleared{}, state<Navigating>), step(NavigationFailed{}, state<Idle>));

  EXPECT_EQ(this->outputs_.calls.back(), "give up");
}

TYPED_TEST(RecoveryTest, GivesANewGoalAllRetriesAgain)
{
  this->sm_.process_event(GoalReceived{});
  this->sm_.process_event(NavigationFailed{});
  this->sm_.process_event(CostmapCleared{});

  expect_transitions(
    this->sm_, step(GoalReceived{}, state<Navigating>),
    step(NavigationFailed{}, state<Recovering>));

  EXPECT_EQ(this->outputs_.calls.back(), "clear local");
}

TYPED_TEST(RecoveryTest, NavigatesToANewGoalAtOnceWhileRecovering)
{
  this->sm_.process_event(GoalReceived{});
  this->sm_.process_event(NavigationFailed{});

  expect_transitions(this->sm_, step(GoalReceived{}, state<Navigating>));

  EXPECT_EQ(this->outputs_.calls.back(), "navigate");
}

TYPED_TEST(RecoveryTest, GivesUpAtOnceWithoutRetries)
{
  this->retries_.max = 0;

  expect_transitions(
    this->sm_, step(GoalReceived{}, state<Navigating>), step(NavigationFailed{}, state<Idle>));

  EXPECT_EQ(this->outputs_.calls.back(), "give up");
}
}  // namespace

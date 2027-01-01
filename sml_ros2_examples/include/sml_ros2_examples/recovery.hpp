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

#ifndef SML_ROS2_EXAMPLES__RECOVERY_HPP_
#define SML_ROS2_EXAMPLES__RECOVERY_HPP_

#include "boost/sml.hpp"

// Recovers when the robot fails to reach a goal. The first failure clears the
// local costmap and tries again, later failures clear the global costmap, and
// once the retries are used up the robot gives up on the goal.
//
// The table is written twice, with named structs and with lambdas, to compare
// the two. Both behave the same; they differ in how they read and show up in
// diagrams.

namespace recovery
{
// Events
struct GoalReceived
{
};
struct NavigationSucceeded
{
};
struct NavigationFailed
{
};
// Sent whether clearing worked or not: navigating again is worth a try
struct CostmapCleared
{
};

// States
struct Idle
{
};
struct Navigating
{
};
struct Recovering
{
};

enum class Costmap
{
  Local,
  Global
};

// Everything the machine does to the outside world
class Outputs
{
public:
  virtual ~Outputs() = default;
  // To the latest goal. The outcome comes back later as NavigationSucceeded
  // or NavigationFailed.
  virtual void navigate() = 0;
  // The outcome comes back later as CostmapCleared
  virtual void clear_costmap(Costmap costmap) = 0;
  virtual void give_up() = 0;
};

// How often a failed goal is tried again, and how often it has been
struct Retries
{
  int max;
  int used = 0;
};

// Guards
struct RetriesLeft
{
  bool operator()(Retries const & retries) const { return retries.used < retries.max; }
};
struct IsFirstFailure
{
  bool operator()(Retries const & retries) const { return retries.used == 0; }
};

// Actions
struct ResetRetries
{
  void operator()(Retries & retries) const { retries.used = 0; }
};
struct UseRetry
{
  void operator()(Retries & retries) const { ++retries.used; }
};
struct Navigate
{
  void operator()(Outputs & outputs) const { outputs.navigate(); }
};
struct ClearCostmap
{
  Costmap costmap;
  void operator()(Outputs & outputs) const { outputs.clear_costmap(costmap); }
};
struct GiveUp
{
  void operator()(Outputs & outputs) const { outputs.give_up(); }
};

struct RecoveryWithStructs
{
  auto operator()() const
  {
    // Also brings in the operators that combine guards and actions
    using namespace boost::sml;  // NOLINT(build/namespaces)

    // clang-format off
    return make_transition_table(
      *state<Idle> + event<GoalReceived> / (ResetRetries{}, Navigate{}) = state<Navigating>,

      state<Navigating> + event<GoalReceived> / (ResetRetries{}, Navigate{}),
      state<Navigating> + event<NavigationSucceeded> = state<Idle>,
      state<Navigating> + event<NavigationFailed> [RetriesLeft{} && IsFirstFailure{}]
        / (UseRetry{}, ClearCostmap{Costmap::Local}) = state<Recovering>,
      state<Navigating> + event<NavigationFailed> [RetriesLeft{} && !IsFirstFailure{}]
        / (UseRetry{}, ClearCostmap{Costmap::Global}) = state<Recovering>,
      state<Navigating> + event<NavigationFailed> [!RetriesLeft{}] / GiveUp{} = state<Idle>,

      state<Recovering> + event<CostmapCleared> / Navigate{} = state<Navigating>,
      state<Recovering> + event<GoalReceived> / (ResetRetries{}, Navigate{}) = state<Navigating>
    );
    // clang-format on
  }
};

struct RecoveryWithLambdas
{
  auto operator()() const
  {
    // Also brings in the operators that combine guards and actions
    using namespace boost::sml;  // NOLINT(build/namespaces)

    // guards
    auto const retries_left = [](Retries const & retries) { return retries.used < retries.max; };
    auto const is_first_failure = [](Retries const & retries) { return retries.used == 0; };

    // actions
    auto const reset_retries = [](Retries & retries) { retries.used = 0; };
    auto const use_retry = [](Retries & retries) { ++retries.used; };
    auto const navigate = [](Outputs & outputs) { outputs.navigate(); };
    auto const clear_local_costmap = [](Outputs & outputs) {
      outputs.clear_costmap(Costmap::Local);
    };
    auto const clear_global_costmap = [](Outputs & outputs) {
      outputs.clear_costmap(Costmap::Global);
    };
    auto const give_up = [](Outputs & outputs) { outputs.give_up(); };

    // clang-format off
    return make_transition_table(
      *state<Idle> + event<GoalReceived> / (reset_retries, navigate) = state<Navigating>,

      state<Navigating> + event<GoalReceived> / (reset_retries, navigate),
      state<Navigating> + event<NavigationSucceeded> = state<Idle>,
      state<Navigating> + event<NavigationFailed> [retries_left && is_first_failure]
        / (use_retry, clear_local_costmap) = state<Recovering>,
      state<Navigating> + event<NavigationFailed> [retries_left && !is_first_failure]
        / (use_retry, clear_global_costmap) = state<Recovering>,
      state<Navigating> + event<NavigationFailed> [!retries_left] / give_up = state<Idle>,

      state<Recovering> + event<CostmapCleared> / navigate = state<Navigating>,
      state<Recovering> + event<GoalReceived> / (reset_retries, navigate) = state<Navigating>
    );
    // clang-format on
  }
};
}  // namespace recovery

#endif  // SML_ROS2_EXAMPLES__RECOVERY_HPP_

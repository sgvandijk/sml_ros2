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

#ifndef SML_ROS2_EXAMPLES__BATTERY_MANAGER_HPP_
#define SML_ROS2_EXAMPLES__BATTERY_MANAGER_HPP_

#include <variant>

#include "boost/sml.hpp"

// Sends the robot to its charger when the battery runs low, and back to work
// once it is full. If docking fails, the robot keeps working, and the next
// low battery reading tries again.

namespace battery_manager
{
// Events
struct BatteryLow
{
};
struct BatteryNormal
{
};
struct BatteryFull
{
};
struct DockingSucceeded
{
};
struct DockingFailed
{
};

// States
struct Working
{
};
struct Docking
{
};
struct Charging
{
};

// Everything the machine does to the outside world
class Outputs
{
public:
  virtual ~Outputs() = default;
  // The outcome comes back later as DockingSucceeded or DockingFailed
  virtual void dock() = 0;
};

struct Context
{
  double low_level;   // fraction of a full charge
  double full_level;  // fraction of a full charge
};

inline std::variant<BatteryLow, BatteryNormal, BatteryFull> classify(
  double charge, Context const & ctx)
{
  if (charge < ctx.low_level) {
    return BatteryLow{};
  }
  if (charge >= ctx.full_level) {
    return BatteryFull{};
  }
  return BatteryNormal{};
}

// Actions
struct SendToDock
{
  void operator()(Outputs & outputs) const { outputs.dock(); }
};

struct BatteryManager
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::on_entry;
    using boost::sml::state;

    // clang-format off
    return boost::sml::make_transition_table(
      *state<Working> + event<BatteryLow> = state<Docking>,

      state<Docking> + on_entry<boost::sml::_> / SendToDock{},
      state<Docking> + event<DockingSucceeded> = state<Charging>,
      state<Docking> + event<DockingFailed> = state<Working>,

      state<Charging> + event<BatteryFull> = state<Working>
    );
    // clang-format on
  }
};
}  // namespace battery_manager

#endif  // SML_ROS2_EXAMPLES__BATTERY_MANAGER_HPP_

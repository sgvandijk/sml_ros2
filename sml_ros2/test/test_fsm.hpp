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

#ifndef TEST_FSM_HPP_
#define TEST_FSM_HPP_

#include "boost/sml.hpp"
#include "sml_ros2/events.hpp"

// A small state machine with a composite state, shared by the tests that
// need a running machine

namespace test_fsm
{
struct Go
{
};
struct Stop
{
};
struct Again
{
};
struct Restart
{
};
struct Ping
{
};
struct BatteryLow
{
};

struct Idle
{
};
struct Driving
{
};
struct BatteryOk
{
};
struct BatteryCritical
{
};

struct Context
{
  int idle_entries = 0;
  int pings = 0;
  int ticks = 0;
};

struct Moving
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Driving> + event<Again> = state<Driving>
    );
    // clang-format on
  }
};

struct Fsm
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Idle> + event<Go> = state<Moving>,
      state<Idle> + boost::sml::on_entry<boost::sml::_> / [](Context & ctx) { ++ctx.idle_entries; },
      state<Moving> + event<Stop> = state<Idle>,
      state<Moving> + event<Restart> = state<Moving>,
      state<Idle> + event<Ping> / [](Context & ctx) { ++ctx.pings; },
      state<Idle> + event<sml_ros2::Tick> / [](Context & ctx) { ++ctx.ticks; }
    );
    // clang-format on
  }
};

// Fsm's mission next to a parallel region for the battery. A low battery
// changes both: the robot stops and the battery becomes critical.
struct Robot
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Idle> + event<Go> = state<Moving>,
      state<Moving> + event<BatteryLow> = state<Idle>,
      *state<BatteryOk> + event<BatteryLow> = state<BatteryCritical>
    );
    // clang-format on
  }
};
}  // namespace test_fsm

#endif  // TEST_FSM_HPP_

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

#include "boost/sml.hpp"

// Behaviour of SML itself that the library's design relies on

namespace
{
struct Depart
{
};
struct Pressed
{
};
struct Released
{
};

struct Docked
{
};
struct Navigating
{
};
struct EmergencyStopped
{
};

struct Log
{
  int navigating_entries = 0;
  int navigating_exits = 0;
};

struct Operating
{
  auto operator()() const
  {
    using namespace boost::sml;  // NOLINT(build/namespaces)
    // clang-format off
    return make_transition_table(
      state<Docked>(H) + event<Depart> = state<Navigating>,
      state<Navigating> + boost::sml::on_entry<_> / [](Log & log) { ++log.navigating_entries; },
      state<Navigating> + boost::sml::on_exit<_> / [](Log & log) { ++log.navigating_exits; }
    );
    // clang-format on
  }
};

struct Fsm
{
  auto operator()() const
  {
    using namespace boost::sml;  // NOLINT(build/namespaces)
    // clang-format off
    return make_transition_table(
      *state<Operating> + event<Pressed> = state<EmergencyStopped>,
      state<EmergencyStopped> + event<Released> = state<Operating>
    );
    // clang-format on
  }
};

class SmlAssumptionsTest : public ::testing::Test
{
protected:
  Log log_;
  boost::sml::sm<Fsm> sm_{log_};
};

// An output call in an inner state's exit action, such as cancelling a goal,
// must not be skipped when an outer transition leaves the composite state
TEST_F(SmlAssumptionsTest, LeavingACompositeStateRunsTheExitActionOfItsActiveInnerState)
{
  sm_.process_event(Depart{});

  sm_.process_event(Pressed{});

  EXPECT_EQ(log_.navigating_exits, 1);
}

// Resuming through a history marker must restart the inner state's work,
// such as re-sending a goal
TEST_F(SmlAssumptionsTest, ReenteringThroughHistoryRunsTheEntryActionOfTheRestoredInnerState)
{
  sm_.process_event(Depart{});
  sm_.process_event(Pressed{});

  sm_.process_event(Released{});

  EXPECT_EQ(log_.navigating_entries, 2);
}
}  // namespace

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
#include "sml_ros2/dump.hpp"

namespace
{
struct Go
{
};
struct Stop
{
};
struct Arrived
{
};
struct Shutdown
{
};

struct Idle
{
};
struct Driving
{
};
struct Parked
{
};

struct IsReady
{
  bool operator()() const { return true; }
};

struct Moving
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      state<Driving>(boost::sml::H) + event<Arrived> / [] {} = state<Parked>,
      state<Parked> + boost::sml::on_entry<boost::sml::_> / [] {},
      state<Parked> + event<Go> / [] {}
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
    using boost::sml::X;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Idle> + event<Go> [IsReady{}] = state<Moving>,
      state<Moving> + event<Stop> [([] { return true; })] = state<Idle>,
      state<Idle> + event<Shutdown> = X
    );
    // clang-format on
  }
};

TEST(PlantUml, DrawsTheTableWithCompositeStatesNested)
{
  auto const uml = sml_ros2::plantuml<Fsm>();

  EXPECT_EQ(
    uml,
    "@startuml\n"
    "[*] --> Idle\n"
    "state Moving {\n"
    "  [H] --> Driving\n"
    "  Driving --> Parked : Arrived / action\n"
    "  Parked : entry / action\n"
    "  Parked : Go / action\n"
    "}\n"
    "Idle --> Moving : Go [IsReady]\n"
    "Moving --> Idle : Stop [guard]\n"
    "Idle --> [*] : Shutdown\n"
    "@enduml\n");
}
struct Dark
{
};
struct LightsOff
{
};
struct LightsOn
{
};
struct BatteryLow
{
};
struct BatteryOk
{
};
struct BatteryCritical
{
};

// A composite state with two regions, inside a table with two regions
struct Patrolling
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Driving> + event<Arrived> = state<Parked>,
      *state<LightsOff> + event<Dark> = state<LightsOn>
    );
    // clang-format on
  }
};

struct Robot
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Idle> + event<Go> = state<Patrolling>,
      *state<BatteryOk> + event<BatteryLow> = state<BatteryCritical>,
      state<Patrolling> + event<Stop> = state<Idle>
    );
    // clang-format on
  }
};

TEST(PlantUml, SeparatesParallelRegionsInsideAStateNamedAfterTheTable)
{
  auto const uml = sml_ros2::plantuml<Robot>();

  EXPECT_EQ(
    uml,
    "@startuml\n"
    "state Robot {\n"
    "  [*] --> Idle\n"
    "  state Patrolling {\n"
    "    [*] --> Driving\n"
    "    Driving --> Parked : Arrived\n"
    "    --\n"
    "    [*] --> LightsOff\n"
    "    LightsOff --> LightsOn : Dark\n"
    "  }\n"
    "  Idle --> Patrolling : Go\n"
    "  Patrolling --> Idle : Stop\n"
    "  --\n"
    "  [*] --> BatteryOk\n"
    "  BatteryOk --> BatteryCritical : BatteryLow\n"
    "}\n"
    "@enduml\n");
}
struct Loading
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Parked> + event<Go> = state<Driving>
    );
    // clang-format on
  }
};

struct Unloading
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Parked> + event<Stop> = state<Driving>
    );
    // clang-format on
  }
};

struct Delivery
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Loading> + event<Arrived> = state<Unloading>
    );
    // clang-format on
  }
};

TEST(PlantUml, MarksTheInitialStateOfEveryCompositeEvenWhenTheyShareItsType)
{
  auto const uml = sml_ros2::plantuml<Delivery>();

  EXPECT_EQ(
    uml,
    "@startuml\n"
    "[*] --> Loading\n"
    "state Loading {\n"
    "  [*] --> Parked\n"
    "  Parked --> Driving : Go\n"
    "}\n"
    "state Unloading {\n"
    "  [*] --> Parked\n"
    "  Parked --> Driving : Stop\n"
    "}\n"
    "Loading --> Unloading : Arrived\n"
    "@enduml\n");
}

struct IsSafe
{
  bool operator()() const { return true; }
};
struct Log
{
  void operator()() const {}
};

struct Combined
{
  auto operator()() const
  {
    // Brings in the operators that combine guards and actions
    using namespace boost::sml;  // NOLINT(build/namespaces)
    // clang-format off
    return make_transition_table(
      *state<Idle> + event<Go> [IsReady{} && !(IsSafe{} || [] { return true; })] / (Log{}, [] {})
        = state<Driving>
    );
    // clang-format on
  }
};

TEST(PlantUml, WritesCombinedGuardsAndActionsAsInTheTable)
{
  auto const uml = sml_ros2::plantuml<Combined>();

  EXPECT_EQ(
    uml,
    "@startuml\n"
    "[*] --> Idle\n"
    "Idle --> Driving : Go [IsReady && !(IsSafe || guard)] / (Log, action)\n"
    "@enduml\n");
}
}  // namespace

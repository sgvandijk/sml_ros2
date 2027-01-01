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
#include <vector>

#include "boost/sml.hpp"
#include "sml_ros2/call.hpp"
#include "sml_ros2/diagram.hpp"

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
  auto const uml = sml_ros2::to_plantuml(sml_ros2::diagram<Fsm>());

  EXPECT_EQ(
    uml,
    "@startuml\n"
    "[*] --> Idle\n"
    "state Moving {\n"
    "  [H] --> Driving\n"
    "  Parked : entry / action\n"
    "  Parked : Go / action\n"
    "  Driving --> Parked : Arrived / action\n"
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
  auto const uml = sml_ros2::to_plantuml(sml_ros2::diagram<Robot>());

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

TEST(PlantUml, KeepsStatesOfTheSameTypeInDifferentCompositesApart)
{
  auto const uml = sml_ros2::to_plantuml(sml_ros2::diagram<Delivery>());

  EXPECT_EQ(
    uml,
    "@startuml\n"
    "state Loading {\n"
    "  state \"Parked\" as Loading_Parked\n"
    "  [*] --> Loading_Parked\n"
    "  state \"Driving\" as Loading_Driving\n"
    "  Loading_Parked --> Loading_Driving : Go\n"
    "}\n"
    "[*] --> Loading\n"
    "state Unloading {\n"
    "  state \"Parked\" as Unloading_Parked\n"
    "  [*] --> Unloading_Parked\n"
    "  state \"Driving\" as Unloading_Driving\n"
    "  Unloading_Parked --> Unloading_Driving : Stop\n"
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
  auto const uml = sml_ros2::to_plantuml(sml_ros2::diagram<Combined>());

  EXPECT_EQ(
    uml,
    "@startuml\n"
    "[*] --> Idle\n"
    "Idle --> Driving : Go [IsReady && !(IsSafe || guard)] / (Log, action)\n"
    "@enduml\n");
}

TEST(Mermaid, KeepsTheNamesOfStatesWithActionsAndShowsHistoryAsInitial)
{
  auto const mermaid = sml_ros2::to_mermaid(sml_ros2::diagram<Fsm>());

  EXPECT_EQ(
    mermaid,
    "stateDiagram-v2\n"
    "[*] --> Idle\n"
    "state Moving {\n"
    "  [*] --> Driving\n"
    "  Parked : Parked\n"
    "  Parked : entry / action\n"
    "  Parked : Go / action\n"
    "  Driving --> Parked : Arrived / action\n"
    "}\n"
    "Idle --> Moving : Go [IsReady]\n"
    "Moving --> Idle : Stop [guard]\n"
    "Idle --> [*] : Shutdown\n");
}

template <class T>
struct Received
{
};
struct Pose
{
};
struct Battery
{
  bool is_ok() const { return true; }
};

struct Special
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Idle> + event<Received<Pose>> [sml_ros2::call<&Battery::is_ok>] = state<Driving>
    );
    // clang-format on
  }
};

TEST(Mermaid, ReplacesCharactersThatItCannotShow)
{
  auto const mermaid = sml_ros2::to_mermaid(sml_ros2::diagram<Special>());

  EXPECT_EQ(
    mermaid,
    "stateDiagram-v2\n"
    "[*] --> Idle\n"
    "Idle --> Driving : Received\u2039Pose\u203A [Battery.is_ok]\n");
}

TEST(Diagram, ListsStatesByPathAndNumbersTheRegionsOfEveryTable)
{
  auto const diagram = sml_ros2::diagram<Robot>();

  auto states = std::vector<std::string>{};
  for (auto const & state : diagram.states) {
    states.push_back(
      state.path + " " + std::to_string(state.region) + (state.initial ? " initial" : ""));
  }
  EXPECT_EQ(diagram.machine, "Robot");
  EXPECT_EQ(
    states, (std::vector<std::string>{
              "Idle 0 initial", "Patrolling 0", "BatteryOk 1 initial", "BatteryCritical 1",
              "Patrolling/Driving 0 initial", "Patrolling/Parked 0",
              "Patrolling/LightsOff 1 initial", "Patrolling/LightsOn 1"}));
}

TEST(Diagram, SplitsTransitionsIntoTheirParts)
{
  auto const diagram = sml_ros2::diagram<Fsm>();

  auto transitions = std::vector<std::vector<std::string>>{};
  for (auto const & t : diagram.transitions) {
    transitions.push_back({t.source, t.target, t.event, t.guard, t.action});
  }
  EXPECT_EQ(
    transitions, (std::vector<std::vector<std::string>>{
                   {"Idle", "Moving", "Go", "IsReady", ""},
                   {"Moving", "Idle", "Stop", "guard", ""},
                   {"Idle", sml_ros2::Diagram::terminated, "Shutdown", "", ""},
                   {"Moving/Driving", "Moving/Parked", "Arrived", "", "action"},
                   {"Moving/Parked", "", "entry", "", "action"},
                   {"Moving/Parked", "", "Go", "", "action"}}));
}
}  // namespace

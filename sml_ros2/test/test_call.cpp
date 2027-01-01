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
enum class Gear
{
  First,
  Reverse
};

class Outputs
{
public:
  virtual ~Outputs() = default;
  virtual void honk() = 0;
  virtual void drive(Gear gear) = 0;
};

class RecordingOutputs : public Outputs
{
public:
  void honk() override { calls.push_back("honk"); }
  void drive(Gear gear) override
  {
    calls.push_back(gear == Gear::First ? "drive forward" : "drive back");
  }

  std::vector<std::string> calls;
};

struct Battery
{
  bool is_ok() const { return ok; }
  void drain() noexcept { ok = false; }

  bool ok = true;
};

struct Go
{
};
struct Idle
{
};
struct Driving
{
};

struct Fsm
{
  auto operator()() const
  {
    // Also brings in the operators that combine guards and actions
    using namespace boost::sml;  // NOLINT(build/namespaces)
    using sml_ros2::call;
    // clang-format off
    return make_transition_table(
      *state<Idle> + event<Go> [call<&Battery::is_ok>]
        / (call<&Outputs::honk>, call<&Outputs::drive, Gear::First>) = state<Driving>,
      state<Idle> + event<Go> [!call<&Battery::is_ok>] / call<&Outputs::honk>
    );
    // clang-format on
  }
};

class CallTest : public ::testing::Test
{
protected:
  Battery battery_;
  RecordingOutputs recorder_;
  Outputs & outputs_ = recorder_;
  boost::sml::sm<Fsm> sm_{battery_, outputs_};
};

TEST_F(CallTest, CallsMethodsWithTheGivenArgumentsAsActions)
{
  sm_.process_event(Go{});

  EXPECT_EQ(recorder_.calls, (std::vector<std::string>{"honk", "drive forward"}));
}

TEST_F(CallTest, UsesTheResultOfAMethodAsAGuard)
{
  battery_.ok = false;

  sm_.process_event(Go{});

  EXPECT_TRUE(sm_.is(boost::sml::state<Idle>));
  EXPECT_EQ(recorder_.calls, (std::vector<std::string>{"honk"}));
}

TEST_F(CallTest, ChangesTheMachinesOwnDependencyNotACopy)
{
  sml_ros2::call<&Battery::drain>(battery_);

  EXPECT_FALSE(battery_.ok);
}

TEST(CallName, ShowsArgumentsAndTheClassUnlessItIsAnInterfaceInDiagrams)
{
  EXPECT_EQ(
    sml_ros2::to_plantuml(sml_ros2::diagram<Fsm>()),
    "@startuml\n"
    "[*] --> Idle\n"
    "Idle : Go [!Battery::is_ok] / honk\n"
    "Idle --> Driving : Go [Battery::is_ok] / (honk, drive(First))\n"
    "@enduml\n");
}
}  // namespace

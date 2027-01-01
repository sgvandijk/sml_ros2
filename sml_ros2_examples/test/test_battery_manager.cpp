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

#include <variant>

#include "boost/sml.hpp"
#include "sml_ros2_examples/battery_manager.hpp"

namespace
{
using boost::sml::state;
using namespace battery_manager;  // NOLINT(build/namespaces)

class FakeOutputs : public battery_manager::Outputs
{
public:
  void dock() override { ++dock_requests; }

  int dock_requests = 0;
};

class BatteryManagerTest : public ::testing::Test
{
protected:
  FakeOutputs outputs_;
  boost::sml::sm<battery_manager::BatteryManager> sm_{
    static_cast<battery_manager::Outputs &>(outputs_)};
};

TEST_F(BatteryManagerTest, DocksWhenTheBatteryRunsLow)
{
  sm_.process_event(BatteryLow{});

  EXPECT_TRUE(sm_.is(state<Docking>));
  EXPECT_EQ(outputs_.dock_requests, 1);
}

TEST_F(BatteryManagerTest, ChargesOnceDocked)
{
  sm_.process_event(BatteryLow{});

  sm_.process_event(DockingSucceeded{});

  EXPECT_TRUE(sm_.is(state<Charging>));
}

TEST_F(BatteryManagerTest, ReturnsToWorkOnceFull)
{
  sm_.process_event(BatteryLow{});
  sm_.process_event(DockingSucceeded{});

  sm_.process_event(BatteryFull{});

  EXPECT_TRUE(sm_.is(state<Working>));
}

TEST_F(BatteryManagerTest, KeepsWorkingAndRetriesOnTheNextLowReadingWhenDockingFails)
{
  sm_.process_event(BatteryLow{});
  sm_.process_event(DockingFailed{});

  auto const working = sm_.is(state<Working>);
  sm_.process_event(BatteryLow{});

  EXPECT_TRUE(working);
  EXPECT_EQ(outputs_.dock_requests, 2);
}

TEST_F(BatteryManagerTest, IgnoresNormalReadingsWhileDocking)
{
  sm_.process_event(BatteryLow{});

  auto const handled = sm_.process_event(BatteryNormal{});

  EXPECT_FALSE(handled);
  EXPECT_EQ(outputs_.dock_requests, 1);
}

TEST(Classify, MapsChargeToLevels)
{
  auto const context = battery_manager::Context{0.2, 0.95};

  EXPECT_TRUE(std::holds_alternative<BatteryLow>(battery_manager::classify(0.1, context)));
  EXPECT_TRUE(std::holds_alternative<BatteryNormal>(battery_manager::classify(0.5, context)));
  EXPECT_TRUE(std::holds_alternative<BatteryFull>(battery_manager::classify(0.95, context)));
}
}  // namespace

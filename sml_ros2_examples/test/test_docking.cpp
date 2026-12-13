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
#include "sml_ros2_examples/docking.hpp"

namespace
{
using boost::sml::state;
using docking::CancelDocking;
using docking::ChargingStarted;
using docking::ChargingStopped;
using docking::Docked;
using docking::Docking;
using docking::DockingTimedOut;
using docking::DockRequested;
using docking::Undocked;

class FakePorts : public docking::Ports
{
public:
  void approach_dock(bool active) override { calls.push_back(active ? "approach" : "stop"); }
  void report_docked() override { calls.push_back("docked"); }
  void report_timed_out() override { calls.push_back("timed out"); }
  void report_canceled() override { calls.push_back("canceled"); }

  std::vector<std::string> calls;
};

class DockingTest : public ::testing::Test
{
protected:
  FakePorts ports_;
  boost::sml::sm<docking::Dock> sm_{static_cast<docking::Ports &>(ports_)};
};

TEST_F(DockingTest, ApproachesTheDockWhenRequested)
{
  sm_.process_event(DockRequested{});

  EXPECT_TRUE(sm_.is(state<Docking>));
  EXPECT_EQ(ports_.calls, (std::vector<std::string>{"approach"}));
}

TEST_F(DockingTest, ReportsDockedOnceChargingStarts)
{
  sm_.process_event(DockRequested{});

  sm_.process_event(ChargingStarted{});

  EXPECT_TRUE(sm_.is(state<Docked>));
  EXPECT_EQ(ports_.calls, (std::vector<std::string>{"approach", "stop", "docked"}));
}

TEST_F(DockingTest, GivesUpWhenChargingDoesNotStartInTime)
{
  sm_.process_event(DockRequested{});

  sm_.process_event(DockingTimedOut{});

  EXPECT_TRUE(sm_.is(state<Undocked>));
  EXPECT_EQ(ports_.calls, (std::vector<std::string>{"approach", "stop", "timed out"}));
}

TEST_F(DockingTest, StopsWhenCanceled)
{
  sm_.process_event(DockRequested{});

  sm_.process_event(CancelDocking{});

  EXPECT_TRUE(sm_.is(state<Undocked>));
  EXPECT_EQ(ports_.calls, (std::vector<std::string>{"approach", "stop", "canceled"}));
}

TEST_F(DockingTest, ReportsDockedAtOnceWhenAlreadyDocked)
{
  sm_.process_event(ChargingStarted{});

  auto const accepted = sm_.process_event(DockRequested{});

  EXPECT_TRUE(accepted);
  EXPECT_TRUE(sm_.is(state<Docked>));
  EXPECT_EQ(ports_.calls, (std::vector<std::string>{"docked"}));
}

TEST_F(DockingTest, RejectsCancelWhenNotDocking)
{
  auto const accepted = sm_.process_event(CancelDocking{});

  EXPECT_FALSE(accepted);
}

TEST_F(DockingTest, IsUndockedOnceChargingStops)
{
  sm_.process_event(ChargingStarted{});

  sm_.process_event(ChargingStopped{});

  EXPECT_TRUE(sm_.is(state<Undocked>));
}
}  // namespace

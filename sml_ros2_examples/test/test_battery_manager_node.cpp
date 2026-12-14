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

#include <memory>

#include "battery_manager_node.hpp"
#include "node_fixture.hpp"
#include "sml_ros2/fake_servers.hpp"

// Checks the node's wiring against a fake docking server

namespace
{
using battery_manager::BatteryManagerNode;
using DockRobot = BatteryManagerNode::DockRobot;
using BatteryState = BatteryManagerNode::BatteryState;

class BatteryManagerNodeTest : public test_support::NodeTest
{
protected:
  void SetUp() override
  {
    NodeTest::SetUp();
    node_ = start<BatteryManagerNode>(
      "battery_manager", rclcpp::NodeOptions{}.parameter_overrides({{"dock_id", "dock_7"}}));
  }

  // Publishes the charge until the node's state changes, as messages sent
  // before the subscription is matched are lost
  void report_charge_until(float charge, std::string const & state)
  {
    auto const msg = BatteryState{}.set__percentage(charge);
    spin_until([this, &msg, &state] {
      battery_->publish(msg);
      return reaches(state, std::chrono::seconds{0});
    });
  }

  sml_ros2::FakeActionServer<DockRobot> dock_server_{*test_node_, "dock_robot"};
  rclcpp::Publisher<BatteryState>::SharedPtr battery_ =
    test_node_->create_publisher<BatteryState>("battery_state", 10);
  std::shared_ptr<BatteryManagerNode> node_;
};

TEST_F(BatteryManagerNodeTest, SendsAGoalForItsDockWhenTheBatteryRunsLow)
{
  ASSERT_TRUE(reaches("Working"));

  report_charge_until(0.1F, "Docking");
  spin_until([this] { return !dock_server_.goals().empty(); });

  ASSERT_EQ(dock_server_.goals().size(), 1U);
  EXPECT_TRUE(dock_server_.goals().front().use_dock_id);
  EXPECT_EQ(dock_server_.goals().front().dock_id, "dock_7");
}

TEST_F(BatteryManagerNodeTest, ChargesOnceTheDockingServerSucceeds)
{
  report_charge_until(0.1F, "Docking");
  spin_until([this] { return !dock_server_.goals().empty(); });

  dock_server_.succeed(DockRobot::Result{}.set__success(true));

  EXPECT_TRUE(reaches("Charging"));
}

TEST_F(BatteryManagerNodeTest, KeepsWorkingWhenTheDockingServerAborts)
{
  report_charge_until(0.1F, "Docking");
  spin_until([this] { return !dock_server_.goals().empty(); });

  dock_server_.abort(DockRobot::Result{}.set__success(false));

  EXPECT_TRUE(reaches("Working"));
}
}  // namespace

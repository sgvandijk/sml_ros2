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

#include <algorithm>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "node_fixture.hpp"
#include "patrol_node.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "simulated_robot_node.hpp"

// Runs the patrol node with the simulated robot of the demo, at high speed

namespace
{
using patrol::PatrolNode;
using simulated_robot::SimulatedRobotNode;
using FollowWaypoints = PatrolNode::FollowWaypoints;

class PatrolDemoTest : public test_support::NodeTest
{
};

TEST_F(PatrolDemoTest, ChargesOnTheWayWhenTheRouteIsTooLongForTheBattery)
{
  auto const charger = rclcpp::Parameter{"charger.x", 2.0};
  auto const robot = start<SimulatedRobotNode>(
    "simulated_robot", rclcpp::NodeOptions{}.parameter_overrides(
                         {charger,
                          {"speed", 20.0},
                          {"initial_charge", 0.5},
                          {"charge_per_metre", 0.05},
                          {"charge_per_second", 2.0}}));
  auto const patrol =
    start<PatrolNode>("patrol", rclcpp::NodeOptions{}.parameter_overrides({charger}));
  auto visited = std::vector<std::string>{};
  auto const states = test_node_->create_subscription<Status>(
    "/patrol/state_machine/state", 10,
    [&visited](Status const & status) { visited.push_back(status.active_states.at(0)); });
  auto const client = rclcpp_action::create_client<FollowWaypoints>(test_node_, "patrol");
  spin_until([&client] { return client->action_server_is_ready(); });
  auto route = std::vector<PatrolNode::PoseStamped>(2);
  route[0].pose.position.x = 10.0;
  auto outcome = std::optional<rclcpp_action::ResultCode>{};
  auto options = rclcpp_action::Client<FollowWaypoints>::SendGoalOptions{};
  options.result_callback = [&outcome](auto const & result) { outcome = result.code; };

  client->async_send_goal(FollowWaypoints::Goal{}.set__poses(route), options);
  spin_until([&outcome] { return outcome.has_value(); });

  EXPECT_EQ(outcome, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_NE(std::find(visited.begin(), visited.end(), "OnPatrol/Charging"), visited.end());
}
}  // namespace

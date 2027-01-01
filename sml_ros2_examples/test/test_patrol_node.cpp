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
#include <optional>
#include <string>
#include <vector>

#include "node_fixture.hpp"
#include "patrol_node.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sml_ros2/fake_servers.hpp"

// Checks the node's wiring against a fake Nav2 and a fake charger

namespace
{
using patrol::PatrolNode;
using BatteryState = PatrolNode::BatteryState;
using FollowWaypoints = PatrolNode::FollowWaypoints;
using NavigateToPose = PatrolNode::NavigateToPose;
using PoseStamped = PatrolNode::PoseStamped;
using SetBool = PatrolNode::SetBool;

PoseStamped pose_at(double x)
{
  auto pose = PoseStamped{};
  pose.header.frame_id = "map";
  pose.pose.position.x = x;
  pose.pose.orientation.w = 1.0;
  return pose;
}

class PatrolNodeTest : public test_support::NodeTest
{
protected:
  void SetUp() override
  {
    NodeTest::SetUp();
    node_ =
      start<PatrolNode>("patrol", rclcpp::NodeOptions{}.parameter_overrides({{"charger.x", -5.0}}));
  }

  // Returns whether the node accepted the route
  bool send_patrol(std::vector<PoseStamped> const & route)
  {
    spin_until([this] { return patrol_->action_server_is_ready(); });
    auto options = rclcpp_action::Client<FollowWaypoints>::SendGoalOptions{};
    auto answered = false;
    auto accepted = false;
    options.goal_response_callback = [&](auto const & handle) {
      answered = true;
      accepted = handle != nullptr;
    };
    options.result_callback = [this](auto const & result) { outcome_ = result.code; };
    patrol_->async_send_goal(FollowWaypoints::Goal{}.set__poses(route), options);
    spin_until([&answered] { return answered; });
    return accepted;
  }

  void expect_navigation_goals(std::size_t count)
  {
    spin_until([this, count] { return navigation_.goals().size() >= count; });
    ASSERT_EQ(navigation_.goals().size(), count);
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
    EXPECT_TRUE(reaches(state, std::chrono::seconds{0}));
  }

  sml_ros2::FakeActionServer<NavigateToPose> navigation_{*test_node_, "navigate_to_pose"};
  sml_ros2::FakeService<SetBool> charger_{
    *test_node_, "charger/enable", SetBool::Response{}.set__success(true)};
  rclcpp::Publisher<BatteryState>::SharedPtr battery_ =
    test_node_->create_publisher<BatteryState>("battery_state", 10);
  rclcpp_action::Client<FollowWaypoints>::SharedPtr patrol_ =
    rclcpp_action::create_client<FollowWaypoints>(test_node_, "patrol");
  std::optional<rclcpp_action::ResultCode> outcome_;
  std::shared_ptr<PatrolNode> node_;
};

TEST_F(PatrolNodeTest, KeepsItsRouteWhenItRefusesAnotherPatrol)
{
  ASSERT_TRUE(send_patrol({pose_at(1.0), pose_at(2.0)}));
  expect_navigation_goals(1);

  auto const accepted = send_patrol({pose_at(7.0), pose_at(8.0)});
  navigation_.succeed(NavigateToPose::Result{});
  expect_navigation_goals(2);

  EXPECT_FALSE(accepted);
  EXPECT_EQ(navigation_.goals().back().pose.pose.position.x, 2.0);
}

TEST_F(PatrolNodeTest, DrivesTheRouteAndSucceeds)
{
  ASSERT_TRUE(send_patrol({pose_at(1.0), pose_at(2.0)}));

  expect_navigation_goals(1);
  navigation_.succeed(NavigateToPose::Result{});
  expect_navigation_goals(2);
  navigation_.succeed(NavigateToPose::Result{});
  spin_until([this] { return outcome_.has_value(); });

  EXPECT_EQ(navigation_.goals()[0].pose, pose_at(1.0));
  EXPECT_EQ(navigation_.goals()[1].pose, pose_at(2.0));
  EXPECT_EQ(outcome_, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(PatrolNodeTest, ChargesWhenLowAndThenCarriesOnToTheSameWaypoint)
{
  ASSERT_TRUE(send_patrol({pose_at(1.0), pose_at(2.0)}));
  expect_navigation_goals(1);

  report_charge_until(0.1F, "OnPatrol/ToCharger");
  expect_navigation_goals(2);
  navigation_.succeed(NavigateToPose::Result{});
  spin_until([this] { return !charger_.requests().empty(); });
  report_charge_until(0.97F, "OnPatrol/Driving");
  expect_navigation_goals(3);

  EXPECT_EQ(navigation_.goals()[1].pose.pose.position.x, -5.0);
  ASSERT_EQ(charger_.requests().size(), 1U);
  EXPECT_TRUE(charger_.requests().front().data);
  EXPECT_EQ(navigation_.goals()[2].pose, pose_at(1.0));
}

TEST_F(PatrolNodeTest, AbortsThePatrolWhenTheChargerRefuses)
{
  charger_.respond_with(SetBool::Response{}.set__success(false));
  ASSERT_TRUE(send_patrol({pose_at(1.0)}));
  expect_navigation_goals(1);

  report_charge_until(0.1F, "OnPatrol/ToCharger");
  expect_navigation_goals(2);
  navigation_.succeed(NavigateToPose::Result{});
  spin_until([this] { return outcome_.has_value(); });

  EXPECT_EQ(outcome_, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(reaches("Idle"));
}

TEST_F(PatrolNodeTest, RejectsAnEmptyRoute)
{
  auto const accepted = send_patrol({});

  EXPECT_FALSE(accepted);
}
}  // namespace

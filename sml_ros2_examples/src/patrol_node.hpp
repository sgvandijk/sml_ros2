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

#ifndef PATROL_NODE_HPP_
#define PATROL_NODE_HPP_

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sml_ros2/action_server.hpp"
#include "sml_ros2/action_trigger.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2/service_trigger.hpp"
#include "sml_ros2_examples/patrol.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace patrol
{
// Offers the `patrol` action, drives through Nav2's `navigate_to_pose`
// action, listens to `battery_state`, switches the charger on through
// `charger/enable`, and implements the machine's ports.
class PatrolNode : public rclcpp::Node, public Ports
{
public:
  using FollowWaypoints = nav2_msgs::action::FollowWaypoints;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using BatteryState = sensor_msgs::msg::BatteryState;
  using SetBool = std_srvs::srv::SetBool;
  using PoseStamped = geometry_msgs::msg::PoseStamped;

  explicit PatrolNode(rclcpp::NodeOptions const & options = rclcpp::NodeOptions{})
  : Node{"patrol", options},
    levels_{declare_parameter("low_level", 0.2), declare_parameter("full_level", 0.95)},
    charger_pose_{charger_pose()},
    charger_timeout_{declare_parameter("charger_timeout", 5.0)},
    machine_{*this, *this, route_, levels_},
    server_{
      machine_, *this, "patrol",
      sml_ros2::ActionServerEvents<FollowWaypoints>{}
        .on_goal([this](FollowWaypoints::Goal const & goal) { return take_route(goal); })
        .on_cancel([] { return PatrolCanceled{}; })},
    navigate_{
      machine_, *this, "navigate_to_pose",
      sml_ros2::ActionEvents<NavigateToPose>{}
        .on_succeeded([](auto const &) { return NavigationSucceeded{}; })
        .on_failed([this](sml_ros2::ActionFailed<NavigateToPose> const & failure) {
          RCLCPP_WARN(get_logger(), "Navigation %s", sml_ros2::to_string(failure.reason));
          return NavigationFailed{};
        })},
    charger_{
      machine_, *this, "charger/enable",
      sml_ros2::ServiceEvents<SetBool>{}
        .on_response([this](SetBool::Response const & response) -> std::optional<ChargerFailed> {
          if (response.success) {
            return std::nullopt;
          }
          RCLCPP_WARN(get_logger(), "The charger refused: %s", response.message.c_str());
          return ChargerFailed{};
        })
        .on_failed([this](sml_ros2::ServiceFailed<SetBool> const & failure) {
          RCLCPP_WARN(get_logger(), "Enabling the charger %s", sml_ros2::to_string(failure.reason));
          return ChargerFailed{};
        })}
  {
    sml_ros2::bind_subscription<BatteryState>(
      machine_, *this, "battery_state", rclcpp::SensorDataQoS(),
      [](BatteryState const & msg) { return BatteryReading{msg.percentage}; });
    machine_.timeout<Charging, ChargingTimedOut>(
      std::chrono::duration<double>{declare_parameter("charging_timeout", 3600.0)});
    machine_.while_in<OnPatrol>(std::chrono::seconds{1}, [this] { publish_progress(); });
    sml_ros2::publish_status(machine_, *this, "~/state", std::chrono::seconds{1});
    sml_ros2::serve_description(machine_, *this);
    machine_.start();
  }

  // Before the members that the ports use are destroyed
  ~PatrolNode() override { machine_.close(); }

  void navigate_to_waypoint(std::size_t index) override
  {
    navigate_.send(NavigateToPose::Goal{}.set__pose(waypoints_.at(index)));
  }

  void navigate_to_charger() override
  {
    navigate_.send(NavigateToPose::Goal{}.set__pose(charger_pose_));
  }

  void stop_navigating() override { navigate_.cancel(); }

  void enable_charger() override
  {
    charger_.call(SetBool::Request{}.set__data(true), charger_timeout_);
  }

  void report_done() override { server_.succeed(FollowWaypoints::Result{}); }

  void report_canceled() override { server_.canceled(FollowWaypoints::Result{}); }

  void report_failed(Failure failure) override
  {
    auto const message =
      failure == Failure::Navigation ? "Navigation failed" : "The robot could not charge";
    RCLCPP_ERROR(get_logger(), "Patrol failed: %s", message);
    server_.abort(
      FollowWaypoints::Result{}
        .set__error_code(FollowWaypoints::Result::UNKNOWN)
        .set__error_msg(message));
  }

private:
  // Patrols drive the route once, from its first waypoint
  std::optional<PatrolRequested> take_route(FollowWaypoints::Goal const & goal)
  {
    if (goal.poses.empty() || goal.number_of_loops != 0 || goal.goal_index != 0) {
      RCLCPP_WARN(
        get_logger(), "Rejected a patrol: it needs waypoints, and no loops or start index");
      return std::nullopt;
    }
    waypoints_ = goal.poses;
    return PatrolRequested{waypoints_.size()};
  }

  PoseStamped charger_pose()
  {
    auto const yaw = declare_parameter("charger.yaw", 0.0);
    auto pose = PoseStamped{};
    pose.header.frame_id = declare_parameter("charger.frame_id", "map");
    pose.pose.position.x = declare_parameter("charger.x", 0.0);
    pose.pose.position.y = declare_parameter("charger.y", 0.0);
    pose.pose.orientation.z = std::sin(yaw / 2);
    pose.pose.orientation.w = std::cos(yaw / 2);
    return pose;
  }

  void publish_progress()
  {
    server_.publish_feedback(
      FollowWaypoints::Feedback{}.set__current_waypoint(
        static_cast<std::uint32_t>(route_.current)));
  }

  Route route_;
  Levels levels_;
  PoseStamped charger_pose_;
  std::chrono::duration<double> charger_timeout_;
  std::vector<PoseStamped> waypoints_;
  sml_ros2::Machine<Patrol, Ports, Route, Levels> machine_;
  sml_ros2::ActionServer<FollowWaypoints> server_;
  sml_ros2::ActionTrigger<NavigateToPose> navigate_;
  sml_ros2::ServiceTrigger<SetBool> charger_;
};
}  // namespace patrol

#endif  // PATROL_NODE_HPP_

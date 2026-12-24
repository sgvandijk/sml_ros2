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

#ifndef SIMULATED_ROBOT_NODE_HPP_
#define SIMULATED_ROBOT_NODE_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <utility>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace simulated_robot
{
// Stands in for a robot with Nav2, a battery and a charger, so the patrol
// example can run without them. It drives straight to every goal of
// `navigate_to_pose`, and driving uses up the battery. `charger/enable`
// charges it while the robot is at the charger.
class SimulatedRobotNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using BatteryState = sensor_msgs::msg::BatteryState;
  using SetBool = std_srvs::srv::SetBool;

  explicit SimulatedRobotNode(rclcpp::NodeOptions const & options = rclcpp::NodeOptions{})
  : Node{"simulated_robot", options},
    speed_{declare_parameter("speed", 1.0)},
    charge_{declare_parameter("initial_charge", 0.6)},
    charge_per_metre_{declare_parameter("charge_per_metre", 0.015)},
    charge_per_second_{declare_parameter("charge_per_second", 0.08)},
    charger_{declare_parameter("charger.x", 0.0), declare_parameter("charger.y", 0.0)}
  {
    fixed_transforms_.sendTransform(transform_to("charger", charger_, 0.0));
  }

private:
  using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;
  struct Position
  {
    double x;
    double y;
  };

  static constexpr auto step = std::chrono::milliseconds{50};

  void drive_to(std::shared_ptr<GoalHandle> goal)
  {
    end_goal(&GoalHandle::abort);
    goal_ = std::move(goal);
  }

  void switch_charger(bool enabled, SetBool::Response & response)
  {
    response.success = !enabled || is_at(charger_);
    response.message = response.success ? "" : "The robot is not at the charger";
    is_charging_ = enabled && response.success;
  }

  void advance()
  {
    auto const seconds = std::chrono::duration<double>{step}.count();
    if (goal_ && goal_->is_canceling()) {
      end_goal(&GoalHandle::canceled);
    }
    if (goal_) {
      auto const & point = goal_->get_goal()->pose.pose.position;
      auto const target = Position{point.x, point.y};
      drive_towards(target, speed_ * seconds);
      if (is_at(target)) {
        end_goal(&GoalHandle::succeed);
      }
    }
    is_charging_ = is_charging_ && is_at(charger_);
    if (is_charging_) {
      charge_ = std::min(1.0, charge_ + charge_per_second_ * seconds);
    }
    transforms_.sendTransform(transform_to("base_link", position_, heading_));
    battery_->publish(BatteryState{}.set__percentage(static_cast<float>(charge_)));
  }

  // Ends the active goal, if any. One that is being canceled ends as such.
  void end_goal(void (GoalHandle::*outcome)(NavigateToPose::Result::SharedPtr))
  {
    if (!goal_) {
      return;
    }
    auto const end = goal_->is_canceling() ? &GoalHandle::canceled : outcome;
    ((*goal_).*end)(std::make_shared<NavigateToPose::Result>());
    goal_.reset();
  }

  void drive_towards(Position target, double distance)
  {
    auto const dx = target.x - position_.x;
    auto const dy = target.y - position_.y;
    auto const remaining = std::hypot(dx, dy);
    auto const driven = std::min(distance, remaining);
    if (driven > 0.0) {
      heading_ = std::atan2(dy, dx);
      position_.x += dx / remaining * driven;
      position_.y += dy / remaining * driven;
      charge_ = std::max(0.0, charge_ - charge_per_metre_ * driven);
    }
  }

  bool is_at(Position place) const
  {
    return std::hypot(place.x - position_.x, place.y - position_.y) < 1e-3;
  }

  geometry_msgs::msg::TransformStamped transform_to(
    char const * frame, Position position, double heading) const
  {
    auto transform = geometry_msgs::msg::TransformStamped{};
    transform.header.stamp = now();
    transform.header.frame_id = "map";
    transform.child_frame_id = frame;
    transform.transform.translation.x = position.x;
    transform.transform.translation.y = position.y;
    transform.transform.rotation.z = std::sin(heading / 2);
    transform.transform.rotation.w = std::cos(heading / 2);
    return transform;
  }

  double speed_;
  double charge_;  // fraction of a full charge
  double charge_per_metre_;
  double charge_per_second_;
  Position charger_;
  Position position_{0.0, 0.0};
  double heading_ = 0.0;
  bool is_charging_ = false;
  std::shared_ptr<GoalHandle> goal_;

  tf2_ros::TransformBroadcaster transforms_{*this};
  tf2_ros::StaticTransformBroadcaster fixed_transforms_{*this};
  rclcpp::Publisher<BatteryState>::SharedPtr battery_ =
    create_publisher<BatteryState>("battery_state", rclcpp::SensorDataQoS());
  rclcpp::Service<SetBool>::SharedPtr charger_switch_ = create_service<SetBool>(
    "charger/enable",
    [this](
      std::shared_ptr<SetBool::Request> const request,
      std::shared_ptr<SetBool::Response> response) { switch_charger(request->data, *response); });
  rclcpp_action::Server<NavigateToPose>::SharedPtr navigation_ =
    rclcpp_action::create_server<NavigateToPose>(
      this, "navigate_to_pose",
      [](rclcpp_action::GoalUUID const &, std::shared_ptr<NavigateToPose::Goal const>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<GoalHandle> const &) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](std::shared_ptr<GoalHandle> goal) { drive_to(std::move(goal)); });
  rclcpp::TimerBase::SharedPtr timer_ = create_wall_timer(step, [this] { advance(); });
};
}  // namespace simulated_robot

#endif  // SIMULATED_ROBOT_NODE_HPP_

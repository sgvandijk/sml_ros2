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

#ifndef BATTERY_MANAGER_NODE_HPP_
#define BATTERY_MANAGER_NODE_HPP_

#include <chrono>
#include <string>

#include "nav2_msgs/action/dock_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sml_ros2/action_trigger.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2_examples/battery_manager.hpp"

namespace battery_manager
{
// Listens to `battery_state`, calls the `dock_robot` action, and implements
// the machine's ports.
class BatteryManagerNode : public rclcpp::Node, public Ports
{
public:
  using DockRobot = nav2_msgs::action::DockRobot;
  using BatteryState = sensor_msgs::msg::BatteryState;

  explicit BatteryManagerNode(rclcpp::NodeOptions const & options = rclcpp::NodeOptions{})
  : Node{"battery_manager", options},
    context_{
      declare_parameter("low_level", 0.2),
      declare_parameter("full_level", 0.95),
    },
    dock_id_{declare_parameter("dock_id", "home_dock")},
    docking_deadline_{declare_parameter("docking_deadline", 60.0)},
    machine_{*this, *this},
    dock_{
      machine_, *this, "dock_robot",
      sml_ros2::ActionEvents<DockRobot>{}
        .on_succeeded([](auto const &) { return DockingSucceeded{}; })
        .on_failed([this](sml_ros2::ActionFailed<DockRobot> const & failure) {
          RCLCPP_WARN(get_logger(), "Docking %s", sml_ros2::to_string(failure.reason));
          return DockingFailed{};
        })
        .on_feedback([this](DockRobot::Feedback const & feedback) {
          RCLCPP_INFO(
            get_logger(), "Docking for %.1f s", rclcpp::Duration{feedback.docking_time}.seconds());
        })}
  {
    sml_ros2::bind_subscription<BatteryState>(
      machine_, *this, "battery_state", rclcpp::SensorDataQoS(),
      [this](BatteryState const & msg) { return classify(msg.percentage, context_); });
    sml_ros2::publish_status(machine_, *this, "~/state", std::chrono::seconds{1});
    sml_ros2::serve_description(machine_, *this);
    machine_.start();
  }

  // Before the members that the ports use are destroyed
  ~BatteryManagerNode() override { machine_.close(); }

  void dock() override
  {
    auto goal = DockRobot::Goal{};
    goal.use_dock_id = true;
    goal.dock_id = dock_id_;
    dock_.send(goal, docking_deadline_);
  }

private:
  Context context_;
  std::string dock_id_;
  std::chrono::duration<double> docking_deadline_;
  sml_ros2::Machine<BatteryManager, Ports> machine_;
  sml_ros2::ActionTrigger<DockRobot> dock_;
};
}  // namespace battery_manager

#endif  // BATTERY_MANAGER_NODE_HPP_

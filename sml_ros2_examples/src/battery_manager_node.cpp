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

#include <chrono>
#include <memory>
#include <string>

#include "nav2_msgs/action/dock_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sml_ros2/action_trigger.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2_examples/battery_manager.hpp"

namespace
{
using namespace std::chrono_literals;
using nav2_msgs::action::DockRobot;
using sensor_msgs::msg::BatteryState;

std::chrono::nanoseconds seconds(double value)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>{value});
}

char const * describe(sml_ros2::ActionFailureReason reason)
{
  switch (reason) {
    case sml_ros2::ActionFailureReason::Unavailable:
      return "docking server not available";
    case sml_ros2::ActionFailureReason::Rejected:
      return "docking request rejected";
    case sml_ros2::ActionFailureReason::Aborted:
      return "docking aborted";
    case sml_ros2::ActionFailureReason::Canceled:
      return "docking canceled";
    case sml_ros2::ActionFailureReason::TimedOut:
      break;
  }
  return "docking took too long";
}

// Listens to `battery_state`, calls the `dock_robot` action, and implements
// the machine's ports.
class BatteryManagerNode : public rclcpp::Node, public battery_manager::Ports
{
public:
  BatteryManagerNode()
  : Node{"battery_manager"},
    context_{
      declare_parameter("low_level", 0.2),
      declare_parameter("full_level", 0.95),
    },
    dock_id_{declare_parameter("dock_id", "home_dock")},
    docking_deadline_{seconds(declare_parameter("docking_deadline", 60.0))},
    machine_{*this, static_cast<battery_manager::Ports &>(*this)},
    dock_{
      machine_, *this, "dock_robot",
      sml_ros2::ActionEvents<DockRobot>{}
        .on_succeeded([](auto const &) { return battery_manager::DockingSucceeded{}; })
        .on_failed([this](sml_ros2::ActionFailure<DockRobot> const & failure) {
          RCLCPP_WARN(get_logger(), "Not docked: %s", describe(failure.reason));
          return battery_manager::DockingFailed{};
        })
        .on_feedback([this](DockRobot::Feedback const & feedback) {
          RCLCPP_INFO(
            get_logger(), "Docking for %.1f s", rclcpp::Duration{feedback.docking_time}.seconds());
        })}
  {
    sml_ros2::bind_subscription<BatteryState>(
      machine_, *this, "battery_state", rclcpp::SensorDataQoS(), [this](BatteryState const & msg) {
        return battery_manager::classify(msg.percentage, context_);
      });
    sml_ros2::publish_status(machine_, *this, "~/state", 1s);
    sml_ros2::serve_description(machine_, *this);
    machine_.start();
  }

  void dock() override
  {
    auto goal = DockRobot::Goal{};
    goal.use_dock_id = true;
    goal.dock_id = dock_id_;
    dock_.send(goal, docking_deadline_);
  }

private:
  battery_manager::Context context_;
  std::string dock_id_;
  std::chrono::nanoseconds docking_deadline_;
  sml_ros2::Machine<battery_manager::BatteryManager, battery_manager::Ports> machine_;
  sml_ros2::ActionTrigger<DockRobot> dock_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BatteryManagerNode>());
  rclcpp::shutdown();
  return 0;
}

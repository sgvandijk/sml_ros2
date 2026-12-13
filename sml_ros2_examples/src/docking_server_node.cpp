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
#include <cstdint>
#include <memory>
#include <variant>

#include "nav2_msgs/action/dock_robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sml_ros2/action_server.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2_examples/docking.hpp"
#include "std_msgs/msg/bool.hpp"

namespace
{
using namespace std::chrono_literals;
using nav2_msgs::action::DockRobot;
using std_msgs::msg::Bool;

std::chrono::nanoseconds seconds(double value)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>{value});
}

DockRobot::Result result(bool success, std::uint16_t error_code = DockRobot::Result::NONE)
{
  return DockRobot::Result{}.set__success(success).set__error_code(error_code);
}

// Offers the `dock_robot` action, listens to `charging`, drives the approach
// controller through `dock_approach/enable`, and implements the machine's
// ports.
class DockingServerNode : public rclcpp::Node, public docking::Ports
{
public:
  DockingServerNode()
  : Node{"docking_server"},
    approach_publisher_{
      create_publisher<Bool>("dock_approach/enable", rclcpp::QoS{1}.transient_local())},
    machine_{*this, static_cast<docking::Ports &>(*this)},
    server_{
      machine_, *this, "dock_robot",
      sml_ros2::ActionServerEvents<DockRobot>{}
        .on_goal([](DockRobot::Goal const &) { return docking::DockRequested{}; })
        .on_cancel([] { return docking::CancelDocking{}; })}
  {
    sml_ros2::bind_subscription<Bool>(
      machine_, *this, "charging", rclcpp::QoS{1}.transient_local(),
      [](Bool const & msg) -> std::variant<docking::ChargingStarted, docking::ChargingStopped> {
        if (msg.data) {
          return docking::ChargingStarted{};
        }
        return docking::ChargingStopped{};
      });
    machine_.timeout<docking::Docking, docking::DockingTimedOut>(
      seconds(declare_parameter("docking_timeout", 30.0)));
    machine_.on_enter<docking::Docking>([this] { docking_since_ = now(); });
    machine_.while_in<docking::Docking>(500ms, [this] { publish_progress(); });
    sml_ros2::publish_status(machine_, *this, "~/state", 1s);
    sml_ros2::serve_description(machine_, *this);
    machine_.start();
  }

  void approach_dock(bool active) override
  {
    approach_publisher_->publish(Bool{}.set__data(active));
  }

  void report_docked() override { server_.succeed(result(true)); }

  void report_timed_out() override
  {
    server_.abort(result(false, DockRobot::Result::FAILED_TO_CHARGE));
  }

  void report_canceled() override { server_.canceled(result(false)); }

private:
  void publish_progress()
  {
    auto feedback = DockRobot::Feedback{};
    feedback.state = DockRobot::Feedback::CONTROLLING;
    feedback.docking_time = now() - docking_since_;
    server_.publish_feedback(feedback);
  }

  rclcpp::Publisher<Bool>::SharedPtr approach_publisher_;
  rclcpp::Time docking_since_;
  sml_ros2::Machine<docking::Dock, docking::Ports> machine_;
  sml_ros2::ActionServer<DockRobot> server_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DockingServerNode>());
  rclcpp::shutdown();
  return 0;
}

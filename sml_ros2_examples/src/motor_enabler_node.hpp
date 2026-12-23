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

#ifndef MOTOR_ENABLER_NODE_HPP_
#define MOTOR_ENABLER_NODE_HPP_

#include <chrono>
#include <variant>

#include "rclcpp/rclcpp.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2/service_trigger.hpp"
#include "sml_ros2_examples/motor_enabler.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace motor_enabler
{
// Calls the motor driver's `motor_driver/enable` service and implements the
// machine's ports.
class MotorEnablerNode : public rclcpp::Node, public Ports
{
public:
  using SetBool = std_srvs::srv::SetBool;

  explicit MotorEnablerNode(rclcpp::NodeOptions const & options = rclcpp::NodeOptions{})
  : Node{"motor_enabler", options},
    call_timeout_{declare_parameter("call_timeout", 1.0)},
    enable_{
      machine_, *this, "motor_driver/enable",
      sml_ros2::ServiceEvents<SetBool>{}
        .on_response(
          [this](SetBool::Response const & response) -> std::variant<MotorsEnabled, EnableFailed> {
            if (response.success) {
              return MotorsEnabled{};
            }
            RCLCPP_WARN(get_logger(), "Motor driver refused: %s", response.message.c_str());
            return EnableFailed{};
          })
        .on_failed([this](sml_ros2::ServiceFailed<SetBool> const & failure) {
          RCLCPP_WARN(get_logger(), "Motor driver %s", sml_ros2::to_string(failure.reason));
          return EnableFailed{};
        })}
  {
    machine_.timeout<Failed, Retry>(
      std::chrono::duration<double>{declare_parameter("retry_delay", 2.0)});
    sml_ros2::publish_status(machine_, *this, "~/state", std::chrono::seconds{1});
    sml_ros2::serve_description(machine_, *this);
    machine_.start();
  }

  // Before the members that the ports use are destroyed
  ~MotorEnablerNode() override { machine_.close(); }

  void request_enable() override
  {
    enable_.call(SetBool::Request{}.set__data(true), call_timeout_);
  }

private:
  std::chrono::duration<double> call_timeout_;
  sml_ros2::Machine<MotorEnabler, Ports> machine_{*this, *this};
  sml_ros2::ServiceTrigger<SetBool> enable_;
};
}  // namespace motor_enabler

#endif  // MOTOR_ENABLER_NODE_HPP_

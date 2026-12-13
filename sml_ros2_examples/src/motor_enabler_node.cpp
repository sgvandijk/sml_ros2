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
#include <variant>

#include "rclcpp/rclcpp.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2/service_trigger.hpp"
#include "sml_ros2_examples/motor_enabler.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace
{
using namespace std::chrono_literals;
using std_srvs::srv::SetBool;

std::chrono::nanoseconds seconds(double value)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>{value});
}

// Calls the motor driver's `motor_driver/enable` service and implements the
// machine's ports.
class MotorEnablerNode : public rclcpp::Node, public motor_enabler::Ports
{
public:
  MotorEnablerNode()
  : Node{"motor_enabler"},
    call_timeout_{seconds(declare_parameter("call_timeout", 1.0))},
    machine_{*this, *this},
    enable_{
      machine_, *this, "motor_driver/enable",
      sml_ros2::ServiceEvents<SetBool>{}
        .on_response(
          [this](SetBool::Response const & response)
            -> std::variant<motor_enabler::MotorsEnabled, motor_enabler::EnableFailed> {
            if (response.success) {
              return motor_enabler::MotorsEnabled{};
            }
            RCLCPP_WARN(get_logger(), "Motor driver refused: %s", response.message.c_str());
            return motor_enabler::EnableFailed{};
          })
        .on_failed([this](sml_ros2::ServiceFailed<SetBool> const & failure) {
          RCLCPP_WARN(
            get_logger(), "Motor driver %s",
            failure.reason == sml_ros2::ServiceFailureReason::Unavailable ? "not available"
                                                                          : "did not answer");
          return motor_enabler::EnableFailed{};
        })}
  {
    machine_.timeout<motor_enabler::Failed, motor_enabler::Retry>(
      seconds(declare_parameter("retry_delay", 2.0)));
    sml_ros2::publish_status(machine_, *this, "~/state", 1s);
    sml_ros2::serve_description(machine_, *this);
    machine_.start();
  }

  void request_enable() override
  {
    enable_.call(SetBool::Request{}.set__data(true), call_timeout_);
  }

private:
  std::chrono::nanoseconds call_timeout_;
  sml_ros2::Machine<motor_enabler::MotorEnabler, motor_enabler::Ports> machine_;
  sml_ros2::ServiceTrigger<SetBool> enable_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotorEnablerNode>());
  rclcpp::shutdown();
  return 0;
}

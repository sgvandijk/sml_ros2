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

#ifndef SML_ROS2__INTROSPECTION_HPP_
#define SML_ROS2__INTROSPECTION_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include "rclcpp/qos.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2_interfaces/msg/state_machine_status.hpp"
#include "sml_ros2_interfaces/msg/state_path.hpp"
#include "sml_ros2_interfaces/srv/describe_state_machine.hpp"

// Functions that let tools look into a running machine. Like the inputs, the
// machine owns what they create.

namespace sml_ros2
{
// Publishes the active states whenever they change, and every period so that
// late joiners see them too
template <class Machine, class Node>
void publish_status(
  Machine & machine, Node & node, std::string const & topic, std::chrono::duration<double> period)
{
  using Status = sml_ros2_interfaces::msg::StateMachineStatus;
  auto const publisher = node.template create_publisher<Status>(topic, rclcpp::QoS{10});
  auto const publish = [publisher, clock = node.get_clock()](Machine & machine) {
    auto status = Status{};
    status.header.stamp = clock->now();
    status.machine = machine.name();
    for (auto & states : machine.active_states()) {
      status.active_states.push_back(
        sml_ros2_interfaces::msg::StatePath{}.set__states(std::move(states)));
    }
    status.last_event = machine.last_event();
    publisher->publish(status);
  };
  // Runs inside process_event, so the machine is there
  machine.on_states_changed([&machine, publish] { publish(machine); });
  detail::MachineAccess::own(machine, publisher);
  detail::MachineAccess::own(
    machine, node.create_timer(
               period, [ref = detail::MachineAccess::ref(machine), publish] { ref.use(publish); },
               machine.callback_group()));
}

// Serves the transition table as PlantUML
template <class Machine, class Node>
void serve_description(Machine & machine, Node & node, std::string const & name = "~/describe")
{
  using Describe = sml_ros2_interfaces::srv::DescribeStateMachine;
  detail::MachineAccess::own(
    machine, node.template create_service<Describe>(
               name,
               [uml = machine.plantuml()](
                 std::shared_ptr<Describe::Request> const,
                 std::shared_ptr<Describe::Response> response) { response->plantuml = uml; },
               rclcpp::ServicesQoS(), machine.callback_group()));
}
}  // namespace sml_ros2

#endif  // SML_ROS2__INTROSPECTION_HPP_

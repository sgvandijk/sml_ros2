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

#ifndef SML_ROS2__INSPECTION_HPP_
#define SML_ROS2__INSPECTION_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "rclcpp/create_publisher.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "sml_ros2/diagram.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2_interfaces/msg/diagram_state.hpp"
#include "sml_ros2_interfaces/msg/diagram_transition.hpp"
#include "sml_ros2_interfaces/msg/state_entry.hpp"
#include "sml_ros2_interfaces/msg/state_machine_diagram.hpp"
#include "sml_ros2_interfaces/msg/state_machine_status.hpp"
#include "sml_ros2_interfaces/srv/describe_state_machine.hpp"

// Functions that let tools look into a running machine. Like the inputs, the
// machine owns what they create.

namespace sml_ros2
{
template <class Machine, class Node>
void publish_status(
  Machine & machine, Node & node, std::string const & topic = "~/state_machine/state");
template <class Machine, class Node>
void publish_diagram(
  Machine & machine, Node & node, std::string const & topic = "~/state_machine/diagram");
template <class Machine, class Node>
void serve_description(
  Machine & machine, Node & node, std::string const & name = "~/state_machine/describe");

// Makes the machine visible from outside: its active states on
// `~/state_machine/state`, and its diagram on `~/state_machine/diagram` and
// through the service `~/state_machine/describe`. A node with several machines
// gives each a name, which takes the place of `state_machine`.
template <class Machine, class Node>
void enable_inspection(Machine & machine, Node & node, std::string const & name = "state_machine")
{
  auto const prefix = "~/" + name + "/";
  publish_status(machine, node, prefix + "state");
  publish_diagram(machine, node, prefix + "diagram");
  serve_description(machine, node, prefix + "describe");
}

// Publishes the active states whenever they change. The topic is latched, so
// late joiners see the current states too.
template <class Machine, class Node>
void publish_status(Machine & machine, Node & node, std::string const & topic)
{
  using Status = sml_ros2_interfaces::msg::StateMachineStatus;
  // Not the node's own create_publisher(): a lifecycle node's publishers are
  // silent while it is inactive
  auto const publisher =
    rclcpp::create_publisher<Status>(node, topic, rclcpp::QoS{1}.transient_local());
  // Runs inside the machine, so the machine is there
  auto const publish = [&machine, publisher, clock = node.get_clock()] {
    auto status = Status{};
    status.header.stamp = clock->now();
    status.machine = machine.name();
    status.active_states = machine.active_states();
    for (auto const & entry : machine.entries()) {
      status.entries.push_back(
        sml_ros2_interfaces::msg::StateEntry{}
          .set__state(entry.state)
          .set__source(entry.source)
          .set__event(entry.event)
          .set__since(entry.since));
    }
    status.last_event = machine.last_event();
    publisher->publish(status);
  };
  machine.on_states_changed(publish);
  detail::MachineAccess::own(machine, publisher);
  auto const started = !machine.active_states().empty();
  if (started) {
    publish();
  }
}

// Publishes the transition table as data, once. The topic is latched, so
// recordings hold the diagram next to the states.
template <class Machine, class Node>
void publish_diagram(Machine & machine, Node & node, std::string const & topic)
{
  using Message = sml_ros2_interfaces::msg::StateMachineDiagram;
  auto const diagram = machine.diagram();
  auto message = Message{};
  message.machine = diagram.machine;
  for (auto const & state : diagram.states) {
    message.states.push_back(
      sml_ros2_interfaces::msg::DiagramState{}
        .set__path(state.path)
        .set__region(static_cast<std::uint32_t>(state.region))
        .set__initial(state.initial)
        .set__history(state.history));
  }
  for (auto const & transition : diagram.transitions) {
    message.transitions.push_back(
      sml_ros2_interfaces::msg::DiagramTransition{}
        .set__source(transition.source)
        .set__target(transition.target)
        .set__event(transition.event)
        .set__guard(transition.guard)
        .set__action(transition.action));
  }
  // See publish_status
  auto const publisher =
    rclcpp::create_publisher<Message>(node, topic, rclcpp::QoS{1}.transient_local());
  detail::MachineAccess::own(machine, publisher);
  publisher->publish(message);
}

// Serves the transition table as Mermaid or PlantUML
template <class Machine, class Node>
void serve_description(Machine & machine, Node & node, std::string const & name)
{
  using Describe = sml_ros2_interfaces::srv::DescribeStateMachine;
  detail::MachineAccess::own(
    machine, node.template create_service<Describe>(
               name,
               [diagram = machine.diagram(), logger = node.get_logger()](
                 std::shared_ptr<Describe::Request> const request,
                 std::shared_ptr<Describe::Response> response) {
                 switch (request->format) {
                   case Describe::Request::MERMAID:
                     response->diagram = to_mermaid(diagram);
                     return;
                   case Describe::Request::PLANTUML:
                     response->diagram = to_plantuml(diagram);
                     return;
                   default:
                     RCLCPP_WARN(logger, "Unknown diagram format %d", request->format);
                 }
               },
               rclcpp::ServicesQoS(), machine.callback_group()));
}
}  // namespace sml_ros2

#endif  // SML_ROS2__INSPECTION_HPP_

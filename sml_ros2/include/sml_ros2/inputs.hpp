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

#ifndef SML_ROS2__INPUTS_HPP_
#define SML_ROS2__INPUTS_HPP_

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>

#include "rclcpp/qos.hpp"
#include "rclcpp/service.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/subscription_options.hpp"
#include "rclcpp/timer.hpp"
#include "sml_ros2/detail/timers.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/machine.hpp"

// Functions that turn ROS inputs into state machine events.
//
// `Machine` is a sml_ros2::Machine, or a stand-in with the same
// `process_event`, `callback_group` and `own`. `Node` is rclcpp::Node
// or rclcpp_lifecycle::LifecycleNode.
//
// A mapper turns an input into what is sent to the machine:
// - an event: always sent;
// - std::optional<Event>: sent unless empty;
// - std::variant<Events...>: the alternative it holds is sent;
// - nothing (void): nothing is sent, for mappers that only log or present.
//
// Where the input itself doesn't matter, an event can take the mapper's place:
// `PathClear{}` does the same as `[](auto const &) { return PathClear{}; }`.
//
// The machine owns the subscription, service or timer created for it.

namespace sml_ros2
{
namespace detail
{
template <class Machine, class Event>
bool dispatch(Machine & machine, Event const & event);
template <class Machine, class Event>
bool dispatch(Machine & machine, std::optional<Event> const & event);
template <class Machine, class... Events>
bool dispatch(Machine & machine, std::variant<Events...> const & event);

// Mapper that sends what it is given
// A mapper that returns the same event for every input
template <class Event>
struct Always
{
  template <class... Args>
  Event const & operator()(Args const &...) const
  {
    return event;
  }

  Event event;
};

template <class T, class = void>
struct IsFunctionObject : std::is_function<std::remove_pointer_t<T>>
{
};
template <class T>
struct IsFunctionObject<T, std::void_t<decltype(&T::operator())>> : std::true_type
{
};

// The mapper for inputs of type Args: `f` itself, or if `f` is an event, a
// mapper that always returns it
template <class... Args, class F>
auto to_mapper(F f)
{
  if constexpr (std::is_invocable_v<F const &, Args...>) {
    return f;
  } else {
    // Without this, it would be sent as if it were an event
    static_assert(
      !IsFunctionObject<F>::value,
      "This mapper cannot be called with its input. Check its parameters, and that it is not "
      "mutable.");
    return Always<F>{std::move(f)};
  }
}

template <class F, class... Args>
using MapperFor = decltype(to_mapper<Args...>(std::declval<F>()));

struct SendAsIs
{
  template <class Event>
  Event const & operator()(Event const & event) const
  {
    return event;
  }
};

// Calls mapper(args...) and sends what it returns, if anything
template <class Machine, class Mapper, class... Args>
bool map_and_dispatch(Machine & machine, Mapper const & mapper, Args const &... args)
{
  if constexpr (std::is_void_v<std::invoke_result_t<Mapper const &, Args const &...>>) {
    mapper(args...);
    return false;
  } else {
    return dispatch(machine, mapper(args...));
  }
}
}  // namespace detail

template <class Msg, class Machine, class Node, class Mapper>
void bind_subscription(
  Machine & machine, Node & node, std::string const & topic, rclcpp::QoS const & qos, Mapper mapper)
{
  auto options = rclcpp::SubscriptionOptions{};
  options.callback_group = machine.callback_group();
  detail::MachineAccess::own(
    machine, node.template create_subscription<Msg>(
               topic, qos,
               [ref = detail::MachineAccess::ref(machine),
                mapper = detail::to_mapper<Msg const &>(std::move(mapper))](Msg const & msg) {
                 ref.use([&](Machine & m) { detail::map_and_dispatch(m, mapper, msg); });
               },
               options));
}

// Sends Received<Msg>{msg} for every message
template <class Msg, class Machine, class Node>
void bind_subscription(
  Machine & machine, Node & node, std::string const & topic, rclcpp::QoS const & qos)
{
  bind_subscription<Msg>(
    machine, node, topic, qos, [](Msg const & msg) { return Received<Msg>{msg}; });
}

// `respond(accepted, response)` fills in the response, where `accepted` is
// whether the event caused a transition
template <class Service, class Machine, class Node, class Mapper, class Responder>
void bind_service(
  Machine & machine, Node & node, std::string const & name, Mapper mapper, Responder respond)
{
  detail::MachineAccess::own(
    machine, node.template create_service<Service>(
               name,
               [ref = detail::MachineAccess::ref(machine),
                mapper = detail::to_mapper<typename Service::Request const &>(std::move(mapper)),
                respond = std::move(respond)](
                 std::shared_ptr<typename Service::Request> const request,
                 std::shared_ptr<typename Service::Response> response) {
                 // A closed machine handles nothing
                 auto const handled = ref.use(
                   [&](Machine & m) { return detail::map_and_dispatch(m, mapper, *request); });
                 respond(handled, *response);
               },
               rclcpp::ServicesQoS(), machine.callback_group()));
}

// Sends Tick every period, in simulated time if the node uses that
template <class Machine, class Node>
void bind_timer(Machine & machine, Node & node, std::chrono::duration<double> period)
{
  detail::MachineAccess::own(
    machine, detail::Timers{node, machine.callback_group()}.every(
               period, [ref = detail::MachineAccess::ref(machine)] {
                 ref.use([](Machine & m) { m.process_event(Tick{}); });
               }));
}

namespace detail
{
template <class Machine, class Event>
bool dispatch(Machine & machine, Event const & event)
{
  return machine.process_event(event);
}

template <class Machine, class Event>
bool dispatch(Machine & machine, std::optional<Event> const & event)
{
  return event && machine.process_event(*event);
}

template <class Machine, class... Events>
bool dispatch(Machine & machine, std::variant<Events...> const & event)
{
  return std::visit([&machine](auto const & e) { return machine.process_event(e); }, event);
}
}  // namespace detail
}  // namespace sml_ros2

#endif  // SML_ROS2__INPUTS_HPP_

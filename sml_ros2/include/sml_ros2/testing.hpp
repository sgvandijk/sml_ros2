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

#ifndef SML_ROS2__TESTING_HPP_
#define SML_ROS2__TESTING_HPP_

#include <gtest/gtest.h>

#include <algorithm>
#include <functional>
#include <initializer_list>
#include <string>
#include <typeindex>
#include <utility>
#include <vector>

#include "boost/sml.hpp"
#include "sml_ros2/detail/sml_types.hpp"

// Helpers for gtest tests of transition tables, without ROS

namespace sml_ros2
{
namespace detail
{
template <class T>
struct Identity
{
  using type = T;
};

// The user's state type behind a `boost::sml::state<T>` marker
template <class Marker>
struct MarkedState;

template <class T>
struct MarkedState<boost::sml::front::state<T>>
{
  using type = typename SubMachine<T>::type;
};

// Active states one region per bracket, e.g. "[Operating, Navigating], [BatteryOk]"
inline std::string describe(std::vector<StatePath> const & paths)
{
  auto out = std::string{};
  for (auto const & path : paths) {
    out += out.empty() ? "[" : ", [";
    for (auto const & state : path) {
      out += (&state == &path.front() ? "" : ", ") + state.name;
    }
    out += "]";
  }
  return out;
}
}  // namespace detail

// One step of a scenario for a machine of type Sm: an event and the state it
// should lead to
template <class Sm>
struct Step
{
  std::function<void(Sm &)> send;
  std::string event;
  std::type_index expected;
  std::string expected_name;
};

// A step not yet tied to a machine type; converts to Step<Sm> for any Sm
template <class Event, class State>
struct UnboundStep
{
  Event event;

  template <class Sm>
  operator Step<Sm>() const  // NOLINT(runtime/explicit): converted inside a braced list
  {
    return Step<Sm>{
      [event = event](Sm & sm) { sm.process_event(event); }, detail::type_name<Event>(),
      typeid(State), detail::type_name<State>()};
  }
};

// step(Event{}, state<Expected>): after Event, Expected is active, at any
// level of nesting and in any region
template <class Event, class Marker>
UnboundStep<Event, typename detail::MarkedState<Marker>::type> step(Event event, Marker)
{
  return {std::move(event)};
}

// Sends each step's event in order, and reports the first step after which
// its state is not active. Later steps are not run, as they would start
// from the wrong state.
template <class Sm>
void expect_transitions(
  Sm & sm, typename detail::Identity<std::initializer_list<Step<Sm>>>::type steps)
{
  auto number = 1;
  for (auto const & step : steps) {
    step.send(sm);
    auto const active = detail::active_states(sm);
    auto const reached = std::any_of(
      active.begin(), active.end(),
      [&step](detail::ActiveState const & state) { return state.id == step.expected; });
    if (!reached) {
      ADD_FAILURE() << "Step " << number << ", " << step.event << ": expected "
                    << step.expected_name << " to be active, but the active states are "
                    << detail::describe(detail::active_paths(sm));
      return;
    }
    ++number;
  }
}
}  // namespace sml_ros2

#endif  // SML_ROS2__TESTING_HPP_

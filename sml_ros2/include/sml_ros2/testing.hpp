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
#include <string>
#include <typeindex>
#include <utility>
#include <vector>

#include "boost/sml.hpp"
#include "sml_ros2/detail/sml_types.hpp"

// Helpers for gtest tests of transition tables, without ROS

namespace sml_ros2
{
// One step of a scenario: an event and the state it should lead to
template <class Event, class State>
struct Step
{
  Event event;
};

namespace detail
{
// The user's state type behind a `boost::sml::state<T>` marker
template <class Marker>
struct MarkedState;

template <class T>
struct MarkedState<boost::sml::front::state<T>>
{
  using type = typename SubMachine<T>::type;
};

template <class Sm, class Event, class State>
bool run_step(Sm & sm, Step<Event, State> const & step, int number);
}  // namespace detail

// step(Event{}, state<Expected>): after Event, Expected is active, at any
// level of nesting and in any region
template <class Event, class Marker>
Step<Event, typename detail::MarkedState<Marker>::type> step(Event event, Marker)
{
  return {std::move(event)};
}

// Sends each step's event in order, and reports the first step after which
// its state is not active. Later steps are not run, as they would start
// from the wrong state.
template <class Sm, class... Events, class... States>
void expect_transitions(Sm & sm, Step<Events, States> const &... steps)
{
  auto number = 0;
  static_cast<void>((detail::run_step(sm, steps, ++number) && ...));
}

namespace detail
{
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

// Returns whether the step reached its state, after reporting it if not
template <class Sm, class Event, class State>
bool run_step(Sm & sm, Step<Event, State> const & step, int number)
{
  sm.process_event(step.event);
  auto const active = active_states(sm);
  auto const reached = std::any_of(active.begin(), active.end(), [](ActiveState const & state) {
    return state.id == std::type_index{typeid(State)};
  });
  if (!reached) {
    ADD_FAILURE() << "Step " << number << ", " << type_name<Event>() << ": expected "
                  << type_name<State>() << " to be active, but the active states are "
                  << describe(active_paths(sm));
  }
  return reached;
}
}  // namespace detail
}  // namespace sml_ros2

#endif  // SML_ROS2__TESTING_HPP_

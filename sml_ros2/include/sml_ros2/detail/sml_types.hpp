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

#ifndef SML_ROS2__DETAIL__SML_TYPES_HPP_
#define SML_ROS2__DETAIL__SML_TYPES_HPP_

#include <regex>
#include <string>
#include <type_traits>
#include <typeindex>
#include <vector>

#include "boost/sml.hpp"

namespace sml_ros2::detail
{
// Strips every qualifier, including those of template arguments and
// anonymous namespaces (spelled differently by GCC and Clang), so
// `a::Received<b::Pose>` becomes `Received<Pose>`.
inline std::string strip_namespaces(std::string const & name)
{
  static auto const qualifier =
    std::regex{R"((\{anonymous\}|\(anonymous namespace\)|[A-Za-z_]\w*)::)"};
  return std::regex_replace(name, qualifier, "");
}

// Computed once per type, since stripping uses a regex
template <class T>
std::string const & type_name()
{
  static auto const name = strip_namespaces(boost::sml::aux::get_type_name<T>());
  return name;
}

// SML represents a composite state as a sub-machine wrapping the user's type
template <class State>
struct SubMachine : std::false_type
{
  using type = State;
};

template <class Fsm, class... Policies>
struct SubMachine<boost::sml::back::sm<boost::sml::back::sm_policy<Fsm, Policies...>>>
: std::true_type
{
  using type = Fsm;
};

struct ActiveState
{
  std::type_index id;
  std::string name;
};

template <class Parent, class Sm>
void collect_active(Sm const & sm, std::vector<ActiveState> & states);

// The active states of an sml::sm, outer states before the states nested in
// them
template <class Sm>
std::vector<ActiveState> active_states(Sm const & sm)
{
  auto states = std::vector<ActiveState>{};
  collect_active<typename SubMachine<Sm>::type>(sm, states);
  return states;
}

template <class Parent, class Sm>
void collect_active(Sm const & sm, std::vector<ActiveState> & states)
{
  sm.template visit_current_states<boost::sml::aux::identity<Parent>>([&](auto state) {
    using Visited = typename decltype(state)::type;
    using State = typename SubMachine<Visited>::type;
    states.push_back(ActiveState{typeid(State), type_name<State>()});
    if constexpr (SubMachine<Visited>::value) {
      collect_active<State>(sm, states);
    }
  });
}
}  // namespace sml_ros2::detail

#endif  // SML_ROS2__DETAIL__SML_TYPES_HPP_

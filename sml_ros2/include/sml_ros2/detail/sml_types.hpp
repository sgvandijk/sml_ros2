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

#include <algorithm>
#include <regex>
#include <string>
#include <type_traits>
#include <typeindex>
#include <utility>
#include <vector>

#include "boost/sml.hpp"

namespace sml_ros2::detail
{
// Strips every qualifier, including those of template arguments and
// anonymous namespaces (which GCC spells in two ways and Clang in a third), so
// `a::Received<b::Pose>` becomes `Received<Pose>`.
inline std::string strip_namespaces(std::string const & name)
{
  static auto const qualifier =
    std::regex{R"((\{anonymous\}|<unnamed>|\(anonymous namespace\)|[A-Za-z_]\w*)::)"};
  return std::regex_replace(name, qualifier, "");
}

// Specialised for types whose own name says too little
template <class T>
struct TypeName
{
  static std::string get() { return strip_namespaces(boost::sml::aux::get_type_name<T>()); }
};

// Computed once per type, since stripping uses a regex
template <class T>
std::string const & type_name()
{
  static auto const name = TypeName<T>::get();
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

// An active innermost state and the composite states it is nested in,
// outermost first
using StatePath = std::vector<ActiveState>;

// "Operating/Navigating"
inline std::string join(StatePath const & path)
{
  auto joined = std::string{};
  for (auto const & state : path) {
    joined += (joined.empty() ? "" : "/") + state.name;
  }
  return joined;
}

template <class Parent, class Sm>
void collect_paths(Sm const & sm, StatePath const & outer, std::vector<StatePath> & paths);

// The active states of an sml::sm, one path per region: a table with
// parallel regions, at any level, has more than one active innermost state
template <class Sm>
std::vector<StatePath> active_paths(Sm const & sm)
{
  auto paths = std::vector<StatePath>{};
  collect_paths<typename SubMachine<Sm>::type>(sm, {}, paths);
  return paths;
}

// Every active state once, outer states before the states nested in them
template <class Sm>
std::vector<ActiveState> active_states(Sm const & sm)
{
  auto states = std::vector<ActiveState>{};
  for (auto const & path : active_paths(sm)) {
    for (auto const & state : path) {
      auto const seen = std::any_of(
        states.begin(), states.end(), [&state](ActiveState const & s) { return s.id == state.id; });
      if (!seen) {
        states.push_back(state);
      }
    }
  }
  return states;
}

template <class Parent, class Sm>
void collect_paths(Sm const & sm, StatePath const & outer, std::vector<StatePath> & paths)
{
  sm.template visit_current_states<boost::sml::aux::identity<Parent>>([&](auto state) {
    using Visited = typename decltype(state)::type;
    using State = typename SubMachine<Visited>::type;
    auto path = outer;
    path.push_back(ActiveState{typeid(State), type_name<State>()});
    if constexpr (SubMachine<Visited>::value) {
      collect_paths<State>(sm, path, paths);
    } else {
      paths.push_back(std::move(path));
    }
  });
}
}  // namespace sml_ros2::detail

#endif  // SML_ROS2__DETAIL__SML_TYPES_HPP_

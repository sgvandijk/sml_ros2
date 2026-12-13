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

#ifndef SML_ROS2__DUMP_HPP_
#define SML_ROS2__DUMP_HPP_

#include <algorithm>
#include <set>
#include <string>
#include <type_traits>
#include <vector>

#include "boost/sml.hpp"
#include "sml_ros2/detail/sml_types.hpp"

namespace sml_ros2
{
namespace detail
{
class PlantUmlWriter;
}  // namespace detail

// PlantUML state diagram of a transition table, with composite states drawn
// nested. Guards and actions show their type name, or just `guard` and
// `action` for lambdas, whose type names carry no meaning.
template <class Fsm>
std::string plantuml();

namespace detail
{
class PlantUmlWriter
{
public:
  template <class Fsm>
  void write_table(int depth)
  {
    write_rows(typename boost::sml::sm<Fsm>::transitions{}, depth);
  }

  std::string str() const
  {
    auto out = std::string{"@startuml\n"};
    for (auto const & line : lines_) {
      out += line + "\n";
    }
    return out + "@enduml\n";
  }

private:
  template <template <class...> class List, class... Rows>
  void write_rows(List<Rows...> const &, int depth)
  {
    (write_row<Rows>(depth), ...);
  }

  template <class Row>
  void write_row(int depth)
  {
    namespace sml = boost::sml;
    using Src = typename Row::src_state;
    using Dst = typename Row::dst_state;
    auto const src = state_name<Src>();
    if constexpr (Row::initial) {
      add_once(depth, std::string{Row::history ? "[H]" : "[*]"} + " --> " + src);
    }
    write_composite<Src>(depth);
    write_composite<Dst>(depth);

    auto const label = transition_label<Row>();
    if constexpr (std::is_same_v<Dst, sml::front::internal>) {
      add(depth, src + " : " + label);
    } else {
      auto const dst =
        std::is_same_v<Dst, sml::back::terminate_state> ? std::string{"[*]"} : state_name<Dst>();
      add(depth, src + " --> " + dst + (label.empty() ? "" : " : " + label));
    }
  }

  template <class State>
  void write_composite(int depth)
  {
    if constexpr (SubMachine<State>::value) {
      using Fsm = typename SubMachine<State>::type;
      if (composites_.insert(type_name<Fsm>()).second) {
        add(depth, "state " + type_name<Fsm>() + " {");
        write_table<Fsm>(depth + 1);
        add(depth, "}");
      }
    }
  }

  template <class Row>
  static std::string transition_label()
  {
    namespace sml = boost::sml;
    using Event = typename Row::event;
    auto label = std::string{};
    if constexpr (std::is_same_v<Event, sml::back::on_entry<sml::_, sml::_>>) {
      label = "entry";
    } else if constexpr (std::is_same_v<Event, sml::back::on_exit<sml::_, sml::_>>) {
      label = "exit";
    } else if constexpr (!std::is_same_v<Event, sml::back::anonymous>) {
      label = type_name<Event>();
    }
    if constexpr (!std::is_same_v<typename Row::guard, sml::front::always>) {
      label += " [" + behaviour_name<typename Row::guard>("guard") + "]";
    }
    if constexpr (!std::is_same_v<typename Row::action, sml::front::none>) {
      label += " / " + behaviour_name<typename Row::action>("action");
    }
    return label.erase(0, label.find_first_not_of(' '));
  }

  template <class State>
  static std::string state_name()
  {
    return type_name<typename SubMachine<State>::type>();
  }

  // SML wraps guards and actions; the wrapped type is the user's
  template <class T>
  struct Unwrap
  {
    using type = T;
  };
  template <class T, class Tag>
  struct Unwrap<boost::sml::aux::zero_wrapper<T, Tag>>
  {
    using type = T;
  };

  template <class Behaviour>
  static std::string behaviour_name(char const * lambda_name)
  {
    auto const name = type_name<typename Unwrap<Behaviour>::type>();
    return name.find("lambda") == std::string::npos ? name : lambda_name;
  }

  void add(int depth, std::string const & line)
  {
    lines_.push_back(std::string(2 * depth, ' ') + line);
  }

  // A state's initial marker is implied by each of its rows
  void add_once(int depth, std::string const & line)
  {
    auto const indented = std::string(2 * depth, ' ') + line;
    if (std::find(lines_.begin(), lines_.end(), indented) == lines_.end()) {
      lines_.push_back(indented);
    }
  }

  std::vector<std::string> lines_;
  std::set<std::string> composites_;
};
}  // namespace detail

template <class Fsm>
std::string plantuml()
{
  auto writer = detail::PlantUmlWriter{};
  writer.write_table<Fsm>(0);
  return writer.str();
}
}  // namespace sml_ros2

#endif  // SML_ROS2__DUMP_HPP_

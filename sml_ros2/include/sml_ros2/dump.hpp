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
#include <cstddef>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <type_traits>
#include <utility>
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
// nested and parallel regions separated by `--`. Guards and actions show
// their type name, or just `guard` and `action` for lambdas, whose type names
// carry no meaning. Combinations show as written: `[a && !b]`, `/ (c, d)`.
template <class Fsm>
std::string plantuml();

namespace detail
{
class PlantUmlWriter
{
public:
  // Parallel regions are drawn inside a state named after the table, as
  // PlantUML separates regions only inside a state
  template <class Fsm>
  void write_machine()
  {
    auto const regions = regions_of(rows<Fsm>());
    if (regions.size() > 1) {
      add(0, "state " + type_name<Fsm>() + " {");
      write_regions(regions, 1);
      add(0, "}");
    } else {
      write_regions(regions, 0);
    }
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
  struct Row
  {
    std::string src;
    std::string dst;  // empty for an internal transition
    std::string label;
    bool initial;
    bool history;
    std::function<void(int depth)> write_composites;
  };
  using Region = std::vector<Row>;

  template <class Fsm>
  std::vector<Row> rows()
  {
    return rows(typename boost::sml::sm<Fsm>::transitions{});
  }

  template <template <class...> class List, class... Rows>
  std::vector<Row> rows(List<Rows...> const &)
  {
    return {row<Rows>()...};
  }

  template <class SmlRow>
  Row row()
  {
    namespace sml = boost::sml;
    using Src = typename SmlRow::src_state;
    using Dst = typename SmlRow::dst_state;
    auto dst = std::string{};
    if constexpr (std::is_same_v<Dst, sml::back::terminate_state>) {
      dst = "[*]";
    } else if constexpr (!std::is_same_v<Dst, sml::front::internal>) {
      dst = state_name<Dst>();
    }
    return Row{
      state_name<Src>(),
      dst,
      transition_label<SmlRow>(),
      SmlRow::initial,
      SmlRow::history,
      [this](int depth) {
        write_composite<Src>(depth);
        write_composite<Dst>(depth);
      }};
  }

  // A table's regions are the groups of states that transitions connect, in
  // the order the table first mentions them. SML gives each region its own
  // initial state.
  static std::vector<Region> regions_of(std::vector<Row> const & rows)
  {
    auto groups = std::vector<std::set<std::string>>{};
    for (auto const & row : rows) {
      auto connected = std::set<std::string>{row.src};
      if (!row.dst.empty() && row.dst != "[*]") {
        connected.insert(row.dst);
      }
      auto const touches = [&connected](std::set<std::string> const & group) {
        return std::any_of(group.begin(), group.end(), [&connected](std::string const & state) {
          return connected.count(state) > 0;
        });
      };
      for (auto const & group : groups) {
        if (touches(group)) {
          connected.insert(group.begin(), group.end());
        }
      }
      groups.erase(std::remove_if(groups.begin(), groups.end(), touches), groups.end());
      groups.push_back(std::move(connected));
    }

    auto regions = std::vector<Region>{};
    auto region_of_group = std::map<std::size_t, std::size_t>{};
    for (auto const & row : rows) {
      auto const group = std::find_if(
        groups.begin(), groups.end(), [&row](auto const & g) { return g.count(row.src) > 0; });
      auto const [it, added] = region_of_group.emplace(group - groups.begin(), regions.size());
      if (added) {
        regions.emplace_back();
      }
      regions[it->second].push_back(row);
    }
    return regions;
  }

  void write_regions(std::vector<Region> const & regions, int depth)
  {
    for (auto const & region : regions) {
      if (&region != &regions.front()) {
        add(depth, "--");
      }
      auto const initial =
        std::find_if(region.begin(), region.end(), [](Row const & row) { return row.initial; });
      if (initial != region.end()) {
        add(depth, std::string{initial->history ? "[H]" : "[*]"} + " --> " + initial->src);
      }
      for (auto const & row : region) {
        write_row(row, depth);
      }
    }
  }

  void write_row(Row const & row, int depth)
  {
    row.write_composites(depth);
    if (row.dst.empty()) {
      add(depth, row.src + " : " + row.label);
    } else {
      add(depth, row.src + " --> " + row.dst + (row.label.empty() ? "" : " : " + row.label));
    }
  }

  template <class State>
  void write_composite(int depth)
  {
    if constexpr (SubMachine<State>::value) {
      using Fsm = typename SubMachine<State>::type;
      if (composites_.insert(type_name<Fsm>()).second) {
        add(depth, "state " + type_name<Fsm>() + " {");
        write_regions(regions_of(rows<Fsm>()), depth + 1);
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
      label += " [" + BehaviourName<typename Row::guard>::of("guard") + "]";
    }
    if constexpr (!std::is_same_v<typename Row::action, sml::front::none>) {
      label += " / " + BehaviourName<typename Row::action>::of("action");
    }
    return label.erase(0, label.find_first_not_of(' '));
  }

  template <class State>
  static std::string state_name()
  {
    return type_name<typename SubMachine<State>::type>();
  }

  // A guard or action as written in the table. SML wraps each callable, and
  // `&&`, `||`, `!` and `(a, b)` combine them into types of their own. A
  // combination inside another is parenthesised, so `!(a && b)` keeps its
  // meaning.
  template <class Behaviour>
  struct BehaviourName
  {
    static std::string of(char const * lambda_name, bool /*nested*/ = false)
    {
      auto const name = type_name<Behaviour>();
      return name.find("lambda") == std::string::npos ? name : lambda_name;
    }
  };
  template <class T, class Tag>
  struct BehaviourName<boost::sml::aux::zero_wrapper<T, Tag>> : BehaviourName<T>
  {
  };
  template <class... Ts>
  struct BehaviourName<boost::sml::front::and_<Ts...>>
  {
    static std::string of(char const * lambda_name, bool nested = false)
    {
      return join<Ts...>(" && ", lambda_name, nested);
    }
  };
  template <class... Ts>
  struct BehaviourName<boost::sml::front::or_<Ts...>>
  {
    static std::string of(char const * lambda_name, bool nested = false)
    {
      return join<Ts...>(" || ", lambda_name, nested);
    }
  };
  template <class T>
  struct BehaviourName<boost::sml::front::not_<T>>
  {
    static std::string of(char const * lambda_name, bool /*nested*/ = false)
    {
      return "!" + BehaviourName<T>::of(lambda_name, true);
    }
  };
  template <class... Ts>
  struct BehaviourName<boost::sml::front::seq_<Ts...>>
  {
    static std::string of(char const * lambda_name, bool /*nested*/ = false)
    {
      return join<Ts...>(", ", lambda_name, true);
    }
  };

  template <class... Ts>
  static std::string join(char const * separator, char const * lambda_name, bool parenthesise)
  {
    auto joined = std::string{};
    ((joined += (joined.empty() ? "" : separator) + BehaviourName<Ts>::of(lambda_name, true)), ...);
    return parenthesise ? "(" + joined + ")" : joined;
  }

  void add(int depth, std::string const & line)
  {
    lines_.push_back(std::string(2 * depth, ' ') + line);
  }

  std::vector<std::string> lines_;
  std::set<std::string> composites_;
};
}  // namespace detail

template <class Fsm>
std::string plantuml()
{
  auto writer = detail::PlantUmlWriter{};
  writer.write_machine<Fsm>();
  return writer.str();
}
}  // namespace sml_ros2

#endif  // SML_ROS2__DUMP_HPP_

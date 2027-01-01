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

#ifndef SML_ROS2__DIAGRAM_HPP_
#define SML_ROS2__DIAGRAM_HPP_

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <functional>
#include <iterator>
#include <set>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "boost/sml.hpp"
#include "sml_ros2/detail/sml_types.hpp"

namespace sml_ros2
{
// A transition table as data. States are written as paths, such as
// "Operating/Navigating" for a state nested in a composite state.
struct Diagram
{
  struct State
  {
    std::string path;
    // Counts the parallel regions of the table the state is in
    std::size_t region;
    bool initial;
    // Entering the composite state resumes the state that was last active
    bool history;
  };

  struct Transition
  {
    std::string source;
    // Empty for an internal transition, `terminated` for one to SML's X
    std::string target;
    // "entry" and "exit" for those actions; empty for an anonymous transition
    std::string event;
    // Empty if there is none. Guards and actions show their type name, or just
    // `guard` and `action` for lambdas, whose type names carry no meaning.
    // Combinations show as written: `a && !b`, `(c, d)`.
    std::string guard;
    std::string action;
  };

  static constexpr auto terminated = "[*]";

  // Name of the outermost transition table
  std::string machine;
  std::vector<State> states;
  std::vector<Transition> transitions;
};

template <class Fsm>
Diagram diagram();

// The diagram as text, with composite states drawn nested and parallel regions
// separated by `--`
std::string to_plantuml(Diagram const & diagram);
// Mermaid has no notation for history, so a history state shows as an initial
// state. It cannot show `::` and `<>` in labels, which become `.` and angle
// quotes.
std::string to_mermaid(Diagram const & diagram);

namespace detail
{
inline std::string parent_of(std::string const & path)
{
  auto const end = path.rfind('/');
  return end == std::string::npos ? "" : path.substr(0, end);
}

inline std::string name_of(std::string const & path) { return path.substr(path.rfind('/') + 1); }

class DiagramBuilder
{
public:
  template <class Fsm>
  Diagram build()
  {
    diagram_.machine = type_name<Fsm>();
    add_table<Fsm>("");
    return std::move(diagram_);
  }

private:
  template <class Fsm>
  void add_table(std::string const & parent)
  {
    auto const first_state = diagram_.states.size();
    auto const first_transition = diagram_.transitions.size();
    add_rows(typename boost::sml::sm<Fsm>::transitions{}, parent);
    number_regions(first_state, first_transition);
    for (auto const & add_composite : std::exchange(composites_, {})) {
      add_composite();
    }
  }

  template <template <class...> class List, class... Rows>
  void add_rows(List<Rows...> const &, std::string const & parent)
  {
    (add_row<Rows>(parent), ...);
  }

  template <class Row>
  void add_row(std::string const & parent)
  {
    namespace sml = boost::sml;
    using Dst = typename Row::dst_state;
    auto transition = Diagram::Transition{};
    transition.source =
      add_state<typename Row::src_state>(parent, bool{Row::initial}, bool{Row::history});
    if constexpr (std::is_same_v<Dst, sml::back::terminate_state>) {
      transition.target = Diagram::terminated;
    } else if constexpr (!std::is_same_v<Dst, sml::front::internal>) {
      transition.target = add_state<Dst>(parent, false, false);
    }
    using Event = typename Row::event;
    if constexpr (std::is_same_v<Event, sml::back::on_entry<sml::_, sml::_>>) {
      transition.event = "entry";
    } else if constexpr (std::is_same_v<Event, sml::back::on_exit<sml::_, sml::_>>) {
      transition.event = "exit";
    } else if constexpr (!std::is_same_v<Event, sml::back::anonymous>) {
      transition.event = type_name<Event>();
    }
    if constexpr (!std::is_same_v<typename Row::guard, sml::front::always>) {
      transition.guard = BehaviourName<typename Row::guard>::of("guard");
    }
    if constexpr (!std::is_same_v<typename Row::action, sml::front::none>) {
      transition.action = BehaviourName<typename Row::action>::of("action");
    }
    diagram_.transitions.push_back(std::move(transition));
  }

  // Returns the state's path
  template <class State>
  std::string add_state(std::string const & parent, bool initial, bool history)
  {
    using Type = typename SubMachine<State>::type;
    auto const path = (parent.empty() ? "" : parent + "/") + type_name<Type>();
    auto const known = std::find_if(
      diagram_.states.begin(), diagram_.states.end(),
      [&path](Diagram::State const & state) { return state.path == path; });
    if (known != diagram_.states.end()) {
      known->initial = known->initial || initial;
      known->history = known->history || history;
      return path;
    }
    diagram_.states.push_back({path, 0, initial, history});
    if constexpr (SubMachine<State>::value) {
      composites_.push_back([this, path] { add_table<Type>(path); });
    }
    return path;
  }

  // A table's regions are the groups of states that transitions connect, in
  // the order the table first mentions them. SML gives each region its own
  // initial state.
  void number_regions(std::size_t first_state, std::size_t first_transition)
  {
    auto & states = diagram_.states;
    // Starts with a region per state, and merges those that are connected
    for (auto i = first_state; i < states.size(); ++i) {
      states[i].region = i;
    }
    auto const region_of = [&states](std::string const & path) {
      return std::find_if(
               states.begin(), states.end(),
               [&path](Diagram::State const & state) { return state.path == path; })
        ->region;
    };
    for (auto i = first_transition; i < diagram_.transitions.size(); ++i) {
      auto const & transition = diagram_.transitions[i];
      if (transition.target.empty() || transition.target == Diagram::terminated) {
        continue;
      }
      auto const a = region_of(transition.source);
      auto const b = region_of(transition.target);
      for (auto s = first_state; s < states.size(); ++s) {
        if (states[s].region == std::max(a, b)) {
          states[s].region = std::min(a, b);
        }
      }
    }
    auto used = std::set<std::size_t>{};
    for (auto i = first_state; i < states.size(); ++i) {
      used.insert(states[i].region);
    }
    for (auto i = first_state; i < states.size(); ++i) {
      states[i].region = std::distance(used.begin(), used.find(states[i].region));
    }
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

  Diagram diagram_;
  std::vector<std::function<void()>> composites_;
};

// PlantUML and Mermaid share most of their notation
enum class Notation
{
  PlantUml,
  Mermaid
};

class DiagramWriter
{
public:
  DiagramWriter(Diagram const & diagram, Notation notation) : diagram_{diagram}, notation_{notation}
  {
  }

  std::string write()
  {
    add(0, is_mermaid() ? "stateDiagram-v2" : "@startuml");
    // Both separate regions only inside a state
    if (has_regions("")) {
      add(0, "state " + diagram_.machine + " {");
      write_table("", 1);
      add(0, "}");
    } else {
      write_table("", 0);
    }
    if (!is_mermaid()) {
      add(0, "@enduml");
    }
    return std::move(text_);
  }

private:
  bool is_mermaid() const { return notation_ == Notation::Mermaid; }

  bool has_regions(std::string const & parent) const
  {
    return std::any_of(
      diagram_.states.begin(), diagram_.states.end(), [&parent](Diagram::State const & state) {
        return state.region > 0 && parent_of(state.path) == parent;
      });
  }

  void write_table(std::string const & parent, int depth)
  {
    for (auto region = std::size_t{0};; ++region) {
      auto states = std::vector<Diagram::State>{};
      std::copy_if(
        diagram_.states.begin(), diagram_.states.end(), std::back_inserter(states),
        [&parent, region](Diagram::State const & state) {
          return state.region == region && parent_of(state.path) == parent;
        });
      if (states.empty()) {
        return;
      }
      if (region > 0) {
        add(depth, "--");
      }
      write_region(states, depth);
    }
  }

  void write_region(std::vector<Diagram::State> const & states, int depth)
  {
    for (auto const & state : states) {
      write_state(state, depth);
    }
    for (auto const & transition : diagram_.transitions) {
      auto const here = std::any_of(
        states.begin(), states.end(),
        [&transition](Diagram::State const & state) { return state.path == transition.source; });
      if (here && !transition.target.empty()) {
        auto const target =
          transition.target == Diagram::terminated ? transition.target : id_of(transition.target);
        auto const label = label_of(transition);
        add(
          depth,
          id_of(transition.source) + " --> " + target + (label.empty() ? "" : " : " + label));
      }
    }
  }

  void write_state(Diagram::State const & state, int depth)
  {
    auto const id = id_of(state.path);
    auto const name = escape(name_of(state.path));
    auto const declaration = "state " + (id == name ? id : "\"" + name + "\" as " + id);
    if (is_composite(state.path)) {
      add(depth, declaration + " {");
      write_table(state.path, depth + 1);
      add(depth, "}");
    } else if (id != name) {
      add(depth, declaration);
    }
    if (state.initial) {
      add(depth, (state.history && !is_mermaid() ? "[H] --> " : "[*] --> ") + id);
    }
    auto first = true;
    for (auto const & transition : diagram_.transitions) {
      if (transition.source == state.path && transition.target.empty()) {
        if (is_mermaid() && first) {
          // Mermaid shows a state's first line in place of its name
          add(depth, id + " : " + name);
        }
        first = false;
        add(depth, id + " : " + label_of(transition));
      }
    }
  }

  bool is_composite(std::string const & path) const
  {
    return std::any_of(
      diagram_.states.begin(), diagram_.states.end(),
      [&path](Diagram::State const & state) { return parent_of(state.path) == path; });
  }

  // The state's name, unless another composite state has one of the same name:
  // both notations would draw those as one state
  std::string id_of(std::string const & path) const
  {
    auto const same_name = std::count_if(
      diagram_.states.begin(), diagram_.states.end(),
      [&path](Diagram::State const & state) { return name_of(state.path) == name_of(path); });
    auto id = same_name > 1 ? path : name_of(path);
    std::replace_if(
      id.begin(), id.end(), [](unsigned char c) { return std::isalnum(c) == 0 && c != '_'; }, '_');
    return id;
  }

  std::string label_of(Diagram::Transition const & transition) const
  {
    auto label = transition.event;
    if (!transition.guard.empty()) {
      label += (label.empty() ? "[" : " [") + transition.guard + "]";
    }
    if (!transition.action.empty()) {
      label += (label.empty() ? "/ " : " / ") + transition.action;
    }
    return escape(label);
  }

  std::string escape(std::string text) const
  {
    if (is_mermaid()) {
      for (auto const & [from, to] :
           {std::pair{"::", "."}, std::pair{"<", "\u2039"}, std::pair{">", "\u203A"}}) {
        for (auto at = text.find(from); at != std::string::npos; at = text.find(from)) {
          text.replace(at, std::string{from}.size(), to);
        }
      }
    }
    return text;
  }

  void add(int depth, std::string const & line)
  {
    text_ += std::string(2 * depth, ' ') + line + "\n";
  }

  Diagram const & diagram_;
  Notation notation_;
  std::string text_;
};
}  // namespace detail

template <class Fsm>
Diagram diagram()
{
  return detail::DiagramBuilder{}.build<Fsm>();
}

inline std::string to_plantuml(Diagram const & diagram)
{
  return detail::DiagramWriter{diagram, detail::Notation::PlantUml}.write();
}

inline std::string to_mermaid(Diagram const & diagram)
{
  return detail::DiagramWriter{diagram, detail::Notation::Mermaid}.write();
}
}  // namespace sml_ros2

#endif  // SML_ROS2__DIAGRAM_HPP_

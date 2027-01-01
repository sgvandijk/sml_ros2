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

#ifndef SML_ROS2__STATE_ENTRY_HPP_
#define SML_ROS2__STATE_ENTRY_HPP_

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

#include "rclcpp/time.hpp"
#include "sml_ros2/diagram.hpp"

namespace sml_ros2
{
// How an active state was entered. States are written as paths, as in Diagram.
struct StateEntry
{
  std::string state;
  // The state the machine left for it, or the state itself after a
  // self-transition. Empty for a state entered at the start,
  // or as the initial state of a composite state.
  std::string source;
  // The event that led to it; empty at the start
  std::string event;
  rclcpp::Time since;
};

namespace detail
{
// The entries of the states that are active after `event`, given those from
// before it. `paths` are the active innermost states, one per region, and
// `reentered` the active states that were left on the way.
inline std::vector<StateEntry> update_entries(
  std::vector<StateEntry> const & before, std::vector<std::string> const & paths,
  std::vector<std::string> const & reentered, std::string const & event, rclcpp::Time const & now)
{
  auto states = std::vector<std::string>{};
  for (auto const & path : paths) {
    for (auto end = path.find('/');; end = path.find('/', end + 1)) {
      auto const state = path.substr(0, end);
      if (std::find(states.begin(), states.end(), state) == states.end()) {
        states.push_back(state);
      }
      if (end == std::string::npos) {
        break;
      }
    }
  }

  auto const was_reentered = [&reentered](std::string const & state) {
    return std::find(reentered.begin(), reentered.end(), state) != reentered.end();
  };
  auto entries = std::vector<StateEntry>{};
  for (auto const & state : states) {
    auto const kept = std::find_if(
      before.begin(), before.end(), [&state](StateEntry const & e) { return e.state == state; });
    if (kept != before.end() && !was_reentered(state)) {
      entries.push_back(*kept);
      continue;
    }
    if (was_reentered(parent_of(state))) {
      entries.push_back({state, "", event, now});
      continue;
    }
    // The state it replaced is the one that was active in the same region of
    // the same table. Regions are always listed in the same order.
    auto const is_sibling = [&state](std::string const & other) {
      return parent_of(other) == parent_of(state);
    };
    auto const region =
      std::count_if(states.begin(), std::find(states.begin(), states.end(), state), is_sibling);
    auto source = std::string{};
    auto seen = std::ptrdiff_t{0};
    for (auto const & old : before) {
      if (is_sibling(old.state) && seen++ == region) {
        source = old.state;
      }
    }
    entries.push_back({state, source, event, now});
  }
  return entries;
}
}  // namespace detail
}  // namespace sml_ros2

#endif  // SML_ROS2__STATE_ENTRY_HPP_

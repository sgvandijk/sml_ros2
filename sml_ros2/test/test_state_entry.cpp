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

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "rclcpp/time.hpp"
#include "sml_ros2/state_entry.hpp"

namespace
{
using sml_ros2::StateEntry;
using sml_ros2::detail::update_entries;

auto const earlier = rclcpp::Time{1, 0};
auto const now = rclcpp::Time{2, 0};

// "state < source, event @ seconds"
std::vector<std::string> describe(std::vector<StateEntry> const & entries)
{
  auto lines = std::vector<std::string>{};
  for (auto const & e : entries) {
    lines.push_back(
      e.state + " < " + e.source + ", " + e.event + " @ " +
      std::to_string(static_cast<int>(e.since.seconds())));
  }
  return lines;
}

TEST(StateEntry, KeepsTheCompositeStateWhenAStateInItChanges)
{
  auto const before = update_entries({}, {"Delivering/Loading"}, {}, "Order", earlier);

  auto const after = update_entries(before, {"Delivering/ToCustomer"}, {}, "Loaded", now);

  EXPECT_EQ(
    describe(after),
    (std::vector<std::string>{
      "Delivering < , Order @ 1", "Delivering/ToCustomer < Delivering/Loading, Loaded @ 2"}));
}

TEST(StateEntry, NamesTheCompositeStateAsTheSourceWhenItIsLeft)
{
  auto const before = update_entries({}, {"Delivering/ToCustomer", "Clear"}, {}, "Order", earlier);

  auto const after = update_entries(before, {"Charging/ToDock", "Clear"}, {}, "BatteryLow", now);

  EXPECT_EQ(
    describe(after), (std::vector<std::string>{
                       "Charging < Delivering, BatteryLow @ 2",
                       "Charging/ToDock < , BatteryLow @ 2", "Clear < , Order @ 1"}));
}

TEST(StateEntry, FindsTheSourceInTheSameRegionOfACompositeState)
{
  auto const before =
    update_entries({}, {"Patrolling/Driving", "Patrolling/LightsOff"}, {}, "Go", earlier);

  auto const after =
    update_entries(before, {"Patrolling/Driving", "Patrolling/LightsOn"}, {}, "Dark", now);

  EXPECT_EQ(
    describe(after), (std::vector<std::string>{
                       "Patrolling < , Go @ 1", "Patrolling/Driving < , Go @ 1",
                       "Patrolling/LightsOn < Patrolling/LightsOff, Dark @ 2"}));
}

TEST(StateEntry, RenewsACompositeStateThatWasEnteredAgainAndTheStatesInIt)
{
  auto const before = update_entries({}, {"Delivering/Loading", "Clear"}, {}, "Order", earlier);

  auto const after = update_entries(
    before, {"Delivering/Loading", "Clear"}, {"Delivering", "Delivering/Loading"}, "Order", now);

  EXPECT_EQ(
    describe(after), (std::vector<std::string>{
                       "Delivering < Delivering, Order @ 2", "Delivering/Loading < , Order @ 2",
                       "Clear < , Order @ 1"}));
}
}  // namespace

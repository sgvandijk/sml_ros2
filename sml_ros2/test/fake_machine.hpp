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

#ifndef FAKE_MACHINE_HPP_
#define FAKE_MACHINE_HPP_

#include <any>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

#include "rclcpp/callback_group.hpp"
#include "sml_ros2/machine.hpp"

namespace test_fakes
{
// Stands in for sml_ros2::Machine: records the events it is sent and keeps
// the entities it is given
class FakeMachine
{
public:
  explicit FakeMachine(rclcpp::CallbackGroup::SharedPtr group) : group_{std::move(group)} {}

  template <class Event>
  bool process_event(Event const & event)
  {
    events.emplace_back(event);
    if (react) {
      react(events.back());
    }
    return accepts;
  }

  rclcpp::CallbackGroup::SharedPtr callback_group() const { return group_; }

  void own(std::shared_ptr<void> entity) { entities.push_back(std::move(entity)); }

  void when_running(std::function<void()> fn) { fn(); }
  void on_reset(std::function<void()> fn) { reset_callbacks.push_back(std::move(fn)); }
  void reset()
  {
    for (auto const & fn : reset_callbacks) {
      fn();
    }
  }

  std::vector<std::any> events;
  std::vector<std::shared_ptr<void>> entities;
  std::vector<std::function<void()>> reset_callbacks;
  bool accepts = true;
  // Runs for every event, as a table action would
  std::function<void(std::any const &)> react;

private:
  friend sml_ros2::detail::MachineAccess;

  rclcpp::CallbackGroup::SharedPtr group_;
  std::shared_ptr<sml_ros2::detail::Lifeline> lifeline_ =
    std::make_shared<sml_ros2::detail::Lifeline>();
};
}  // namespace test_fakes

#endif  // FAKE_MACHINE_HPP_

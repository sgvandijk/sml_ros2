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

#ifndef SML_ROS2__DETAIL__ONE_SHOT_TIMERS_HPP_
#define SML_ROS2__DETAIL__ONE_SHOT_TIMERS_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <utility>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_timers_interface.hpp"
#include "rclcpp/timer.hpp"

namespace sml_ros2::detail
{
// Creates timers that fire once, in one callback group
class OneShotTimers
{
public:
  template <class Node>
  OneShotTimers(Node & node, rclcpp::CallbackGroup::SharedPtr group)
  : node_base_{node.get_node_base_interface()},
    node_timers_{node.get_node_timers_interface()},
    clock_{node.get_clock()},
    group_{std::move(group)}
  {
  }

  // After `delay` on the node's clock, so it follows simulated time
  rclcpp::TimerBase::SharedPtr after(std::chrono::nanoseconds delay, std::function<void()> fn) const
  {
    return create(clock_, delay, std::move(fn));
  }

  // As soon as the executor gets to it
  rclcpp::TimerBase::SharedPtr soon(std::function<void()> fn) const
  {
    return create(steady_clock_, std::chrono::nanoseconds{0}, std::move(fn));
  }

private:
  rclcpp::TimerBase::SharedPtr create(
    rclcpp::Clock::SharedPtr clock, std::chrono::nanoseconds delay, std::function<void()> fn) const
  {
    return rclcpp::create_timer(
      node_base_, node_timers_, std::move(clock), rclcpp::Duration{delay},
      [fn = std::move(fn)](rclcpp::TimerBase & timer) {
        timer.cancel();
        fn();
      },
      group_);
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_;
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr node_timers_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Clock::SharedPtr steady_clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  rclcpp::CallbackGroup::SharedPtr group_;
};
}  // namespace sml_ros2::detail

#endif  // SML_ROS2__DETAIL__ONE_SHOT_TIMERS_HPP_

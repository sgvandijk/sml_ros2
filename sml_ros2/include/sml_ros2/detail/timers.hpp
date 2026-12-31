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

#ifndef SML_ROS2__DETAIL__TIMERS_HPP_
#define SML_ROS2__DETAIL__TIMERS_HPP_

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
// Creates a node's timers in one callback group
class Timers
{
public:
  template <class Node>
  Timers(Node & node, rclcpp::CallbackGroup::SharedPtr group)
  : node_base_{node.get_node_base_interface()},
    node_timers_{node.get_node_timers_interface()},
    node_clock_{node.get_clock()},
    group_{std::move(group)}
  {
  }

  // Every `period`, in simulated time if the node uses that
  rclcpp::TimerBase::SharedPtr every(
    std::chrono::duration<double> period, std::function<void()> fn) const
  {
    return rclcpp::create_timer(
      node_base_, node_timers_, clock(), to_ros(period), std::move(fn), group_);
  }

  // Every `period` of wall time, for checks that must go on while simulated
  // time stands still
  rclcpp::TimerBase::SharedPtr every_steady(
    std::chrono::duration<double> period, std::function<void()> fn) const
  {
    return rclcpp::create_timer(
      node_base_, node_timers_, steady_clock_, to_ros(period), std::move(fn), group_);
  }

  // Once, after `delay`, in simulated time if the node uses that
  rclcpp::TimerBase::SharedPtr after(
    std::chrono::duration<double> delay, std::function<void()> fn) const
  {
    return once(clock(), delay, std::move(fn));
  }

  // Once, after `delay` of wall time, for waits that must end while simulated
  // time stands still
  rclcpp::TimerBase::SharedPtr after_steady(
    std::chrono::duration<double> delay, std::function<void()> fn) const
  {
    return once(steady_clock_, delay, std::move(fn));
  }

  // Once, as soon as the executor gets to it
  rclcpp::TimerBase::SharedPtr soon(std::function<void()> fn) const
  {
    return after_steady(std::chrono::duration<double>{0}, std::move(fn));
  }

private:
  // Without simulated time the node's clock is the system clock. A correction
  // of that would make timers fire early or late, so those get a steady clock.
  rclcpp::Clock::SharedPtr clock() const
  {
    auto const is_simulated =
      node_clock_->get_clock_type() == RCL_ROS_TIME && node_clock_->ros_time_is_active();
    return is_simulated ? node_clock_ : steady_clock_;
  }

  rclcpp::TimerBase::SharedPtr once(
    rclcpp::Clock::SharedPtr clock, std::chrono::duration<double> delay,
    std::function<void()> fn) const
  {
    return rclcpp::create_timer(
      node_base_, node_timers_, std::move(clock), to_ros(delay),
      [fn = std::move(fn)](rclcpp::TimerBase & timer) {
        timer.cancel();
        fn();
      },
      group_);
  }

  static rclcpp::Duration to_ros(std::chrono::duration<double> duration)
  {
    return rclcpp::Duration{std::chrono::duration_cast<std::chrono::nanoseconds>(duration)};
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_;
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr node_timers_;
  rclcpp::Clock::SharedPtr node_clock_;
  rclcpp::Clock::SharedPtr steady_clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  rclcpp::CallbackGroup::SharedPtr group_;
};
}  // namespace sml_ros2::detail

#endif  // SML_ROS2__DETAIL__TIMERS_HPP_

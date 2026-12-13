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

#ifndef SML_ROS2__LOGGER_HPP_
#define SML_ROS2__LOGGER_HPP_

#include <utility>

#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"
#include "sml_ros2/detail/sml_types.hpp"

namespace sml_ros2
{
// Boost.SML logger policy that writes to an rclcpp logger. Transitions are
// logged at INFO, events, guards and actions at DEBUG.
class RclcppLogger
{
public:
  explicit RclcppLogger(rclcpp::Logger logger) : logger_{std::move(logger)} {}

  template <class SM, class TEvent>
  void log_process_event(TEvent const &)
  {
    RCLCPP_DEBUG(
      logger_, "[%s][process_event] %s", detail::type_name<SM>().c_str(),
      detail::type_name<TEvent>().c_str());
  }

  template <class SM, class TGuard, class TEvent>
  void log_guard(TGuard const &, TEvent const &, bool result)
  {
    RCLCPP_DEBUG(
      logger_, "[%s][guard] %s %s %s", detail::type_name<SM>().c_str(),
      detail::type_name<TGuard>().c_str(), detail::type_name<TEvent>().c_str(),
      result ? "[OK]" : "[Reject]");
  }

  template <class SM, class TAction, class TEvent>
  void log_action(TAction const &, TEvent const &)
  {
    RCLCPP_DEBUG(
      logger_, "[%s][action] %s %s", detail::type_name<SM>().c_str(),
      detail::type_name<TAction>().c_str(), detail::type_name<TEvent>().c_str());
  }

  template <class SM, class TSrcState, class TDstState>
  void log_state_change(TSrcState const & src, TDstState const & dst)
  {
    RCLCPP_INFO(
      logger_, "[%s][transition] %s -> %s", detail::type_name<SM>().c_str(),
      detail::strip_namespaces(src.c_str()).c_str(), detail::strip_namespaces(dst.c_str()).c_str());
  }

private:
  rclcpp::Logger logger_;
};
}  // namespace sml_ros2

#endif  // SML_ROS2__LOGGER_HPP_

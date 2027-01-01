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

#ifndef SML_ROS2__DETAIL__SERVER_WAIT_HPP_
#define SML_ROS2__DETAIL__SERVER_WAIT_HPP_

#include <chrono>
#include <functional>
#include <utility>

#include "rclcpp/timer.hpp"
#include "sml_ros2/detail/timers.hpp"

namespace sml_ros2::detail
{
// Checks for a server until it is stopped or the time is up
class ServerWait
{
public:
  void start(
    Timers const & timers, std::chrono::duration<double> limit, std::function<void()> check,
    std::function<void()> give_up)
  {
    stop();
    if (limit.count() > 0) {
      checks_ = timers.every_steady(std::chrono::milliseconds{100}, std::move(check));
      end_ = timers.after(limit, std::move(give_up));
    } else {
      end_ = timers.soon(std::move(give_up));
    }
  }

  void stop()
  {
    for (auto const & timer : {checks_, end_}) {
      if (timer) {
        timer->cancel();
      }
    }
  }

private:
  rclcpp::TimerBase::SharedPtr checks_;
  rclcpp::TimerBase::SharedPtr end_;
};
}  // namespace sml_ros2::detail

#endif  // SML_ROS2__DETAIL__SERVER_WAIT_HPP_

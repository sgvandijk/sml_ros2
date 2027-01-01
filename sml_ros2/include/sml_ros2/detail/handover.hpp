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

#ifndef SML_ROS2__DETAIL__HANDOVER_HPP_
#define SML_ROS2__DETAIL__HANDOVER_HPP_

#include <functional>
#include <mutex>
#include <utility>
#include <vector>

#include "rclcpp/timer.hpp"
#include "sml_ros2/detail/timers.hpp"

namespace sml_ros2::detail
{
// Passes functions on to the executor, which runs them in the order they came.
// For callbacks that hold a lock of their caller.
class Handover
{
public:
  // `run_pending` is to call run()
  void pass(Timers const & timers, std::function<void()> fn, std::function<void()> run_pending)
  {
    auto const lock = std::lock_guard{mutex_};
    pending_.push_back(std::move(fn));
    if (pending_.size() == 1) {
      timer_ = timers.soon(std::move(run_pending));
    }
  }

  void run()
  {
    auto const pending = [this] {
      auto const lock = std::lock_guard{mutex_};
      return std::exchange(pending_, {});
    }();
    for (auto const & fn : pending) {
      fn();
    }
  }

private:
  std::mutex mutex_;
  std::vector<std::function<void()>> pending_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace sml_ros2::detail

#endif  // SML_ROS2__DETAIL__HANDOVER_HPP_

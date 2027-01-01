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

#ifndef SML_ROS2__ACTION_SERVER_HPP_
#define SML_ROS2__ACTION_SERVER_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp_action/create_server.hpp"
#include "rclcpp_action/server.hpp"
#include "sml_ros2/detail/timers.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/machine.hpp"

namespace sml_ros2
{
namespace detail
{
template <class Action>
struct DefaultGoalReceived
{
  GoalReceived<Action> operator()(typename Action::Goal const & goal) const
  {
    return GoalReceived<Action>{goal};
  }
};

template <class Action>
struct DefaultCancelRequested
{
  CancelRequested<Action> operator()() const { return CancelRequested<Action>{}; }
};
}  // namespace detail

// Says what an ActionServer sends for goals and cancel requests. Each mapper
// returns what the mappers of inputs return. An event can take the place of a
// mapper that always returns it. By default a goal sends
// GoalReceived<Action>{goal} and a cancel request sends
// CancelRequested<Action>.
template <
  class Action, class OnGoal = detail::DefaultGoalReceived<Action>,
  class OnCancel = detail::DefaultCancelRequested<Action>>
struct ActionServerEvents
{
  // `f(Goal const &)`, or an event
  template <class F>
  ActionServerEvents<Action, detail::MapperFor<F, typename Action::Goal const &>, OnCancel> on_goal(
    F f) const
  {
    return {detail::to_mapper<typename Action::Goal const &>(std::move(f)), map_cancel};
  }

  // `f()`, or an event
  template <class F>
  ActionServerEvents<Action, OnGoal, detail::MapperFor<F>> on_cancel(F f) const
  {
    return {map_goal, detail::to_mapper(std::move(f))};
  }

  OnGoal map_goal;
  OnCancel map_cancel;
};

// Offers an action whose goals and cancel requests become events. Output
// implementations report progress and end the goal through it.
//
// One goal at a time: a goal is accepted when its event causes a transition. It
// then replaces the active goal, if any, which is aborted. During that event,
// the methods already act on the new goal. A cancel request is accepted when its event
// causes a transition; the machine then ends the goal with canceled().
//
// The machine owns the server. A handle used after its machine is gone does
// nothing.
template <class Action>
class ActionServer
{
public:
  using Goal = typename Action::Goal;
  using Result = typename Action::Result;
  using Feedback = typename Action::Feedback;

  template <class Machine, class Node, class Events = ActionServerEvents<Action>>
  ActionServer(Machine & machine, Node & node, std::string const & name, Events events = {})
  {
    auto const core = std::make_shared<Core>(node, machine.callback_group());
    auto const ref = detail::MachineAccess::ref(machine);
    core->on_goal = [ref, map = std::move(events.map_goal)](Goal const & goal) {
      return ref.use([&](Machine & m) { return detail::map_and_dispatch(m, map, goal); });
    };
    core->on_cancel = [ref, map = std::move(events.map_cancel)] {
      return ref.use([&](Machine & m) { return detail::map_and_dispatch(m, map); });
    };
    core->server = rclcpp_action::create_server<Action>(
      node.get_node_base_interface(), node.get_node_clock_interface(),
      node.get_node_logging_interface(), node.get_node_waitables_interface(), name,
      [weak = std::weak_ptr{core}](
        rclcpp_action::GoalUUID const &, std::shared_ptr<Goal const> goal) {
        auto const self = weak.lock();
        return self ? self->handle_goal(*goal) : rclcpp_action::GoalResponse::REJECT;
      },
      [weak = std::weak_ptr{core}](std::shared_ptr<typename Core::GoalHandle> handle) {
        auto const self = weak.lock();
        return self ? self->handle_cancel(handle) : rclcpp_action::CancelResponse::REJECT;
      },
      [weak = std::weak_ptr{core}](std::shared_ptr<typename Core::GoalHandle> handle) {
        if (auto const self = weak.lock()) {
          self->handle_accepted(std::move(handle));
        }
      },
      rcl_action_server_get_default_options(), machine.callback_group());
    // The machine no longer knows the goal, so nothing else would end it
    detail::MachineAccess::on_reset(machine, [weak = std::weak_ptr{core}] {
      if (auto const self = weak.lock()) {
        self->end(Result{}, &Core::GoalHandle::abort);
      }
    });
    detail::MachineAccess::own(machine, core);
    core_ = core;
  }

  // Whether a goal is active and not yet ended
  bool has_goal() const
  {
    auto const core = core_.lock();
    if (!core) {
      return false;
    }
    auto const lock = std::lock_guard{core->mutex};
    return core->has_goal();
  }

  // Dropped while no goal is active. Feedback for a goal that is still being
  // accepted is sent shortly after. If the goal ends before that, the client
  // may not get it.
  void publish_feedback(Feedback feedback)
  {
    if (auto const core = core_.lock()) {
      core->publish_feedback(std::move(feedback));
    }
  }

  // succeed(), abort() and canceled() end the active goal, if any. The result
  // reaches the client once the executor gets to it.
  void succeed(Result result) { end(std::move(result), &Core::GoalHandle::succeed); }

  void abort(Result result) { end(std::move(result), &Core::GoalHandle::abort); }

  // For a goal whose cancel request was accepted; any other goal is aborted
  void canceled(Result result) { end(std::move(result), &Core::GoalHandle::canceled); }

private:
  // Its callbacks hold it weakly: the machine owns it, and may be destroyed
  // while the executor runs one of them
  struct Core : std::enable_shared_from_this<Core>
  {
    using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

    template <class Node>
    Core(Node & node, rclcpp::CallbackGroup::SharedPtr group)
    : timers{node, std::move(group)}, logger{node.get_logger()}
    {
    }

    rclcpp_action::GoalResponse handle_goal(Goal const & goal)
    {
      {
        auto const lock = std::lock_guard{mutex};
        send_result();
        send_early_feedback();
        // Before the event, as the machine may end the goal while taking it
        replaced_goal = std::move(goal_handle);
        goal_handle.reset();
        state = State::Accepting;
      }
      auto const accepted = on_goal(goal);
      auto const lock = std::lock_guard{mutex};
      if (!accepted) {
        early_feedback.clear();
        ending.reset();
        goal_handle = std::move(replaced_goal);
        replaced_goal.reset();
        state = goal_handle ? State::Active : State::Idle;
        return rclcpp_action::GoalResponse::REJECT;
      }
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    void handle_accepted(std::shared_ptr<GoalHandle> handle)
    {
      auto const lock = std::lock_guard{mutex};
      if (replaced_goal) {
        RCLCPP_INFO(logger, "Aborted the active goal: a new one replaced it");
        replaced_goal->abort(std::make_shared<Result>());
        replaced_goal.reset();
      }
      goal_handle = std::move(handle);
      if (state == State::Accepting) {
        state = State::Active;
      }
      if (!early_feedback.empty()) {
        // Clients drop feedback for a goal until they know it was accepted
        auto const head_start = std::chrono::milliseconds{50};
        feedback_timer = timers.after_steady(head_start, [weak = this->weak_from_this()] {
          if (auto const self = weak.lock()) {
            auto const lock = std::lock_guard{self->mutex};
            self->send_early_feedback();
          }
        });
      }
    }

    rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandle> const & handle)
    {
      {
        auto const lock = std::lock_guard{mutex};
        if (handle != goal_handle || state != State::Active) {
          return rclcpp_action::CancelResponse::REJECT;
        }
      }
      return on_cancel() ? rclcpp_action::CancelResponse::ACCEPT
                         : rclcpp_action::CancelResponse::REJECT;
    }

    bool has_goal() const { return state == State::Accepting || state == State::Active; }

    void publish_feedback(Feedback feedback)
    {
      auto const lock = std::lock_guard{mutex};
      if (state == State::Accepting || (state == State::Active && !early_feedback.empty())) {
        early_feedback.push_back(std::move(feedback));
      } else if (state == State::Active) {
        goal_handle->publish_feedback(std::make_shared<Feedback>(std::move(feedback)));
      } else {
        RCLCPP_DEBUG(logger, "Dropped feedback: no active goal");
      }
    }

    // The caller holds the mutex
    void send_early_feedback()
    {
      if (!goal_handle) {
        return;
      }
      for (auto & feedback : early_feedback) {
        goal_handle->publish_feedback(std::make_shared<Feedback>(std::move(feedback)));
      }
      early_feedback.clear();
    }

    // Applied from the executor: the goal's handle may not have been handed
    // over yet, and a cancel request only takes effect once its callback has
    // returned
    void end(Result result, void (GoalHandle::*outcome)(std::shared_ptr<Result>))
    {
      auto const lock = std::lock_guard{mutex};
      if (!has_goal()) {
        return;
      }
      state = State::Ending;
      ending = Ending{std::make_shared<Result>(std::move(result)), outcome};
      end_timer = timers.soon([weak = this->weak_from_this()] {
        if (auto const self = weak.lock()) {
          auto const lock = std::lock_guard{self->mutex};
          self->send_result();
        }
      });
    }

    // Of the goal that the machine has ended, if any. The caller holds the
    // mutex.
    void send_result()
    {
      if (!ending || !goal_handle) {
        return;
      }
      send_early_feedback();
      auto const [message, outcome] = *ending;
      ending.reset();
      if (outcome == &GoalHandle::canceled && !goal_handle->is_canceling()) {
        RCLCPP_WARN(logger, "Aborting the goal instead: no cancel request was accepted");
        goal_handle->abort(message);
      } else {
        ((*goal_handle).*outcome)(message);
      }
      goal_handle.reset();
      state = State::Idle;
    }

    enum class State
    {
      Idle,
      Accepting,  // the goal's event is being processed
      Active,
      Ending,  // the machine ended the goal; its result is yet to be sent
    };

    struct Ending
    {
      std::shared_ptr<Result> result;
      void (GoalHandle::*outcome)(std::shared_ptr<Result>);
    };

    detail::Timers timers;
    rclcpp::Logger logger;
    std::function<bool(Goal const &)> on_goal;
    std::function<bool()> on_cancel;

    mutable std::mutex mutex;
    State state = State::Idle;
    std::shared_ptr<GoalHandle> goal_handle;
    // The active goal, while the machine is asked to take a new one
    std::shared_ptr<GoalHandle> replaced_goal;
    std::optional<Ending> ending;
    // Published while the goal was being accepted, and what came after it
    // until that is sent
    std::vector<Feedback> early_feedback;
    rclcpp::TimerBase::SharedPtr feedback_timer;
    rclcpp::TimerBase::SharedPtr end_timer;
    // Last, so it is gone before the goal handle: one that is destroyed with
    // its goal still active reports that to the server, which throws once ROS
    // has shut down
    typename rclcpp_action::Server<Action>::SharedPtr server;
  };

  void end(Result result, void (Core::GoalHandle::*outcome)(std::shared_ptr<Result>))
  {
    if (auto const core = core_.lock()) {
      core->end(std::move(result), outcome);
    }
  }

  std::weak_ptr<Core> core_;
};
}  // namespace sml_ros2

#endif  // SML_ROS2__ACTION_SERVER_HPP_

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

#ifndef SML_ROS2__ACTION_TRIGGER_HPP_
#define SML_ROS2__ACTION_TRIGGER_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>

#include "rclcpp/timer.hpp"
#include "rclcpp_action/client.hpp"
#include "rclcpp_action/create_client.hpp"
#include "rclcpp_action/exceptions.hpp"
#include "sml_ros2/detail/one_shot_timers.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/machine.hpp"

namespace sml_ros2
{
enum class ActionFailureReason
{
  Unavailable,
  Rejected,
  Aborted,
  Canceled,  // by someone other than this trigger
  TimedOut,
};

template <class Action>
struct ActionFailure
{
  ActionFailureReason reason;
  // What the server sent with an aborted or canceled goal
  std::optional<typename Action::Result> result;
};

namespace detail
{
template <class Action>
struct DefaultActionSucceeded
{
  ActionSucceeded<Action> operator()(typename Action::Result const & result) const
  {
    return ActionSucceeded<Action>{result};
  }
};

template <class Action>
struct DefaultActionFailure
{
  using Event = std::variant<
    ActionUnavailable<Action>, ActionRejected<Action>, ActionAborted<Action>,
    ActionCanceled<Action>, ActionTimedOut<Action>>;

  Event operator()(ActionFailure<Action> const & failure) const
  {
    switch (failure.reason) {
      case ActionFailureReason::Unavailable:
        return ActionUnavailable<Action>{};
      case ActionFailureReason::Rejected:
        return ActionRejected<Action>{};
      case ActionFailureReason::Aborted:
        return ActionAborted<Action>{failure.result.value_or(typename Action::Result{})};
      case ActionFailureReason::Canceled:
        return ActionCanceled<Action>{};
      case ActionFailureReason::TimedOut:
        break;
    }
    return ActionTimedOut<Action>{};
  }
};

struct IgnoreFeedback
{
};
}  // namespace detail

// Says what an ActionTrigger sends for each outcome. Each mapper returns what
// the mappers of inputs return: an event, std::optional<Event>,
// std::variant<Events...> or nothing. By default:
// - success sends ActionSucceeded<Action>{result};
// - a failure sends ActionUnavailable, ActionRejected, ActionAborted{result},
//   ActionCanceled or ActionTimedOut;
// - feedback is ignored.
template <
  class Action, class OnSucceeded = detail::DefaultActionSucceeded<Action>,
  class OnFailed = detail::DefaultActionFailure<Action>, class OnFeedback = detail::IgnoreFeedback>
struct ActionEvents
{
  // `f(Result const &)`
  template <class F>
  ActionEvents<Action, F, OnFailed, OnFeedback> on_succeeded(F f) const
  {
    return {std::move(f), map_failure, map_feedback};
  }

  // `f(ActionFailure<Action> const &)`
  template <class F>
  ActionEvents<Action, OnSucceeded, F, OnFeedback> on_failed(F f) const
  {
    return {map_success, std::move(f), map_feedback};
  }

  // `f(Feedback const &)`
  template <class F>
  ActionEvents<Action, OnSucceeded, OnFailed, F> on_feedback(F f) const
  {
    return {map_success, map_failure, std::move(f)};
  }

  OnSucceeded map_success;
  OnFailed map_failure;
  OnFeedback map_feedback;
};

// An action client whose every outcome becomes an event. Port
// implementations call it from table actions; the machine learns how the
// goal went from the events that follow.
//
// Only the current goal produces events: a new goal or cancel() cancels the
// earlier goal on the server and drops whatever it still sends.
//
// The machine owns the client. A trigger used after its machine is gone does
// nothing.
template <class Action>
class ActionTrigger
{
public:
  using Goal = typename Action::Goal;
  using Result = typename Action::Result;
  using Feedback = typename Action::Feedback;

  template <class Machine, class Node, class Events = ActionEvents<Action>>
  ActionTrigger(Machine & machine, Node & node, std::string const & name, Events events = {})
  {
    auto const core = std::make_shared<Core>(node, machine.callback_group());
    core->client = rclcpp_action::create_client<Action>(
      node.get_node_base_interface(), node.get_node_graph_interface(),
      node.get_node_logging_interface(), node.get_node_waitables_interface(), name,
      machine.callback_group());
    core->on_succeeded = [&machine, map = std::move(events.map_success)](Result const & r) {
      detail::map_and_dispatch(machine, map, r);
    };
    core->on_failure =
      [&machine, map = std::move(events.map_failure)](ActionFailure<Action> const & failure) {
        detail::map_and_dispatch(machine, map, failure);
      };
    if constexpr (!std::is_same_v<decltype(events.map_feedback), detail::IgnoreFeedback>) {
      core->on_feedback = [&machine, map = std::move(events.map_feedback)](Feedback const & f) {
        detail::map_and_dispatch(machine, map, f);
      };
    }
    detail::MachineAccess::own(machine, core);
    core_ = core;
  }

  // Sends the goal, cancelling any goal still running. Without a server
  // ready, the failure is Unavailable. With a deadline, the goal is cancelled
  // and the failure is TimedOut if no result arrives in time.
  void send(Goal goal, std::optional<std::chrono::nanoseconds> deadline = std::nullopt)
  {
    if (auto const core = core_.lock()) {
      core->send(std::move(goal), deadline);
    }
  }

  // Cancels the current goal, if any, without sending an event
  void cancel()
  {
    if (auto const core = core_.lock()) {
      auto const lock = std::lock_guard{core->mutex};
      core->abandon_current();
    }
  }

  // Whether a server is ready to take a goal
  bool is_ready() const
  {
    auto const core = core_.lock();
    return core && core->client->action_server_is_ready();
  }

private:
  struct Core
  {
    using Client = rclcpp_action::Client<Action>;
    using GoalHandle = typename Client::GoalHandle;

    template <class Node>
    Core(Node & node, rclcpp::CallbackGroup::SharedPtr group) : timers{node, std::move(group)}
    {
    }

    void send(Goal goal, std::optional<std::chrono::nanoseconds> deadline)
    {
      auto const lock = std::lock_guard{mutex};
      abandon_current();
      auto const id = generation;
      // Sent from the executor, as the caller is a table action, which must
      // not process events itself
      if (!client->action_server_is_ready()) {
        timer = timers.soon([this, id] { fail(id, {ActionFailureReason::Unavailable, {}}); });
        return;
      }
      auto options = typename Client::SendGoalOptions{};
      options.goal_response_callback = [this, id](typename GoalHandle::SharedPtr handle) {
        accept(id, std::move(handle));
      };
      if (on_feedback) {
        options.feedback_callback =
          [this, id](typename GoalHandle::SharedPtr, std::shared_ptr<Feedback const> feedback) {
            forward_feedback(id, *feedback);
          };
      }
      options.result_callback = [this, id](typename GoalHandle::WrappedResult const & result) {
        finish(id, result);
      };
      client->async_send_goal(goal, options);
      if (deadline) {
        timer = timers.after(*deadline, [this, id] { time_out(id); });
      }
    }

    void accept(std::uint64_t id, typename GoalHandle::SharedPtr handle)
    {
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          // Replaced or cancelled before the server accepted it
          if (handle) {
            cancel_on_server(handle);
          }
          return;
        }
        if (handle) {
          goal_handle = std::move(handle);
          return;
        }
        end_current();
      }
      on_failure({ActionFailureReason::Rejected, {}});
    }

    void forward_feedback(std::uint64_t id, Feedback const & feedback)
    {
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          return;
        }
      }
      on_feedback(feedback);
    }

    void finish(std::uint64_t id, typename GoalHandle::WrappedResult const & result)
    {
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          return;
        }
        end_current();
      }
      switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          on_succeeded(*result.result);
          return;
        case rclcpp_action::ResultCode::CANCELED:
          on_failure({ActionFailureReason::Canceled, *result.result});
          return;
        case rclcpp_action::ResultCode::ABORTED:
        case rclcpp_action::ResultCode::UNKNOWN:
          break;
      }
      on_failure({ActionFailureReason::Aborted, *result.result});
    }

    void fail(std::uint64_t id, ActionFailure<Action> const & failure)
    {
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          return;
        }
        end_current();
      }
      on_failure(failure);
    }

    void time_out(std::uint64_t id)
    {
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          return;
        }
        abandon_current();
      }
      on_failure({ActionFailureReason::TimedOut, {}});
    }

    // Cancels the current goal on the server and makes every outstanding
    // callback of it stale
    void abandon_current()
    {
      if (goal_handle) {
        cancel_on_server(goal_handle);
      }
      end_current();
    }

    // Makes every outstanding callback of the current goal stale
    void end_current()
    {
      ++generation;
      goal_handle.reset();
      if (timer) {
        timer->cancel();
      }
    }

    void cancel_on_server(typename GoalHandle::SharedPtr const & handle)
    {
      try {
        client->async_cancel_goal(handle);
      } catch (rclcpp_action::exceptions::UnknownGoalHandleError const &) {
        // The goal already finished, so there is nothing left to cancel
      }
    }

    detail::OneShotTimers timers;
    typename Client::SharedPtr client;
    std::function<void(Result const &)> on_succeeded;
    std::function<void(ActionFailure<Action> const &)> on_failure;
    std::function<void(Feedback const &)> on_feedback;

    std::mutex mutex;
    std::uint64_t generation = 0;
    typename GoalHandle::SharedPtr goal_handle;
    rclcpp::TimerBase::SharedPtr timer;
  };

  std::weak_ptr<Core> core_;
};
}  // namespace sml_ros2

#endif  // SML_ROS2__ACTION_TRIGGER_HPP_

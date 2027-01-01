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

#include "rclcpp/logging.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp_action/client.hpp"
#include "rclcpp_action/create_client.hpp"
#include "rclcpp_action/exceptions.hpp"
#include "sml_ros2/detail/handover.hpp"
#include "sml_ros2/detail/server_wait.hpp"
#include "sml_ros2/detail/timers.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/machine.hpp"

namespace sml_ros2
{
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

struct IgnoreFeedback
{
};
}  // namespace detail

// Says what an ActionTrigger sends for each outcome. Each mapper returns what
// the mappers of inputs return: an event, std::optional<Event>,
// std::variant<Events...> or nothing. An event can take the place of a mapper
// that always returns it. By default:
// - success sends ActionSucceeded<Action>{result};
// - a failure sends ActionFailed<Action>{reason, result};
// - feedback is ignored.
template <
  class Action, class OnSucceeded = detail::DefaultActionSucceeded<Action>,
  class OnFailed = detail::SendAsIs, class OnFeedback = detail::IgnoreFeedback>
struct ActionEvents
{
  // `f(Result const &)`, or an event
  template <class F>
  ActionEvents<Action, detail::MapperFor<F, typename Action::Result const &>, OnFailed, OnFeedback>
  on_succeeded(F f) const
  {
    return {
      detail::to_mapper<typename Action::Result const &>(std::move(f)), map_failure, map_feedback};
  }

  // `f(ActionFailed<Action> const &)`, or an event
  template <class F>
  ActionEvents<Action, OnSucceeded, detail::MapperFor<F, ActionFailed<Action> const &>, OnFeedback>
  on_failed(F f) const
  {
    return {
      map_success, detail::to_mapper<ActionFailed<Action> const &>(std::move(f)), map_feedback};
  }

  // `f(Feedback const &)`, or an event
  template <class F>
  ActionEvents<
    Action, OnSucceeded, OnFailed, detail::MapperFor<F, typename Action::Feedback const &>>
  on_feedback(F f) const
  {
    return {
      map_success, map_failure, detail::to_mapper<typename Action::Feedback const &>(std::move(f))};
  }

  OnSucceeded map_success;
  OnFailed map_failure;
  OnFeedback map_feedback;
};

// An action client whose every outcome becomes an event. Output
// implementations call it from table actions; the machine learns how the
// goal went from the events that follow. Failures are also logged as
// warnings.
//
// Only the current goal produces events: a new goal or cancel() cancels the
// earlier goal on the server and drops whatever it still sends. To hear when
// the goal has really ended, use request_cancel() instead.
//
// A server that disappears while a goal is active would never send its
// result. The trigger checks for the server every second while a goal is
// active, and fails the goal as Unavailable once it has been missing for two
// checks in a row.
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
    core->make_client =
      [base = node.get_node_base_interface(), graph = node.get_node_graph_interface(),
       logging = node.get_node_logging_interface(), waitables = node.get_node_waitables_interface(),
       name, group = machine.callback_group()] {
        return rclcpp_action::create_client<Action>(base, graph, logging, waitables, name, group);
      };
    core->client = core->make_client();
    auto const ref = detail::MachineAccess::ref(machine);
    core->on_succeeded = [ref, map = std::move(events.map_success)](Result const & r) {
      ref.use([&](Machine & m) { detail::map_and_dispatch(m, map, r); });
    };
    core->on_failure = [ref, map = std::move(events.map_failure), logger = node.get_logger(),
                        name](ActionFailed<Action> const & failure) {
      ref.use([&](Machine & m) {
        RCLCPP_WARN(logger, "Action %s %s", name.c_str(), to_string(failure.reason));
        detail::map_and_dispatch(m, map, failure);
      });
    };
    if constexpr (!std::is_same_v<decltype(events.map_feedback), detail::IgnoreFeedback>) {
      core->on_feedback = [ref, map = std::move(events.map_feedback)](Feedback const & f) {
        ref.use([&](Machine & m) { detail::map_and_dispatch(m, map, f); });
      };
    }
    core->when_running = [ref](std::function<void()> fn) {
      ref.use([&fn](Machine & m) { detail::MachineAccess::when_running(m, std::move(fn)); });
    };
    detail::MachineAccess::on_reset(machine, [weak = std::weak_ptr{core}] {
      if (auto const self = weak.lock()) {
        self->cancel();
      }
    });
    detail::MachineAccess::own(machine, core);
    core_ = core;
  }

  // Lets later goals wait this long for a server to appear. By default they
  // don't wait.
  void set_server_timeout(std::chrono::duration<double> timeout)
  {
    if (auto const core = core_.lock()) {
      auto const lock = std::lock_guard{core->mutex};
      core->server_timeout = timeout;
    }
  }

  // Sends the goal, cancelling any goal still running. Without a server
  // ready, it fails as Unavailable, see set_server_timeout(). With a deadline,
  // the goal is cancelled and fails as TimedOut if no result arrives in time.
  // Waiting for the server counts towards that.
  void send(Goal goal, std::optional<std::chrono::duration<double>> deadline = std::nullopt)
  {
    if (auto const core = core_.lock()) {
      core->send(std::move(goal), deadline);
    }
  }

  // Cancels the current goal, if any, without sending an event
  void cancel()
  {
    if (auto const core = core_.lock()) {
      core->cancel();
    }
  }

  // Asks the server to cancel the current goal, which stays the current one.
  // How it ends arrives as usual: as Canceled, or as another outcome if the
  // goal ended first or the server refuses to cancel it. Without a goal, this
  // does nothing and no event follows.
  void request_cancel()
  {
    if (auto const core = core_.lock()) {
      core->request_cancel();
    }
  }

  // Whether a server is ready to take a goal
  bool is_ready() const
  {
    auto const core = core_.lock();
    if (!core) {
      return false;
    }
    auto const lock = std::lock_guard{core->mutex};
    return core->client->action_server_is_ready();
  }

private:
  // Its callbacks hold it weakly: the machine owns it, and may be destroyed
  // while the executor runs one of them
  struct Core : std::enable_shared_from_this<Core>
  {
    using Client = rclcpp_action::Client<Action>;
    using GoalHandle = typename Client::GoalHandle;

    template <class Node>
    Core(Node & node, rclcpp::CallbackGroup::SharedPtr group) : timers{node, std::move(group)}
    {
    }

    void send(Goal goal, std::optional<std::chrono::duration<double>> deadline)
    {
      auto const lock = std::lock_guard{mutex};
      abandon_current();
      auto const id = generation;
      auto const weak = this->weak_from_this();
      if (deadline) {
        timer = timers.after(*deadline, [weak, id] {
          if (auto const self = weak.lock()) {
            self->time_out(id);
          }
        });
      }
      if (client->action_server_is_ready()) {
        send_now(id, goal);
        return;
      }
      // Fails from the executor, as the caller is a table action, which must
      // not process events itself
      phase = Phase::WaitingForServer;
      wait_for_server.start(
        timers, server_timeout,
        [weak, id, goal = std::move(goal)] {
          if (auto const self = weak.lock()) {
            self->send_once_ready(id, goal);
          }
        },
        [weak, id] {
          if (auto const self = weak.lock()) {
            self->fail(id, {ActionFailureReason::Unavailable, {}});
          }
        });
    }

    void send_once_ready(std::uint64_t id, Goal const & goal)
    {
      auto const lock = std::lock_guard{mutex};
      if (id == generation && client->action_server_is_ready()) {
        wait_for_server.stop();
        send_now(id, goal);
      }
    }

    // The caller holds the mutex
    void send_now(std::uint64_t id, Goal const & goal)
    {
      phase = Phase::Sent;
      auto const weak = this->weak_from_this();
      auto options = typename Client::SendGoalOptions{};
      options.goal_response_callback = [weak, id](typename GoalHandle::SharedPtr handle) {
        hand_over(weak, [id, handle = std::move(handle)](Core & core) { core.accept(id, handle); });
      };
      if (on_feedback) {
        options.feedback_callback =
          [weak, id](typename GoalHandle::SharedPtr, std::shared_ptr<Feedback const> feedback) {
            hand_over(weak, [id, feedback = std::move(feedback)](Core & core) {
              core.forward_feedback(id, *feedback);
            });
          };
      }
      options.result_callback = [weak, id](typename GoalHandle::WrappedResult const & result) {
        hand_over(weak, [id, result](Core & core) { core.finish(id, result); });
      };
      client->async_send_goal(goal, options);
      watch = timers.every_steady(std::chrono::seconds{1}, [weak, id] {
        if (auto const self = weak.lock()) {
          self->check_server(id);
        }
      });
    }

    // The client calls its callbacks while it holds locks that sending a goal
    // takes too. A machine that reacts with a new goal, such as after a
    // rejection, would freeze if it ran inside them.
    static void hand_over(std::weak_ptr<Core> const & weak, std::function<void(Core &)> fn)
    {
      if (auto const self = weak.lock()) {
        self->handover.pass(
          self->timers,
          [weak, fn = std::move(fn)] {
            if (auto const core = weak.lock()) {
              fn(*core);
            }
          },
          [weak] {
            if (auto const core = weak.lock()) {
              core->handover.run();
            }
          });
      }
    }

    void cancel()
    {
      auto const lock = std::lock_guard{mutex};
      abandon_current();
    }

    void request_cancel()
    {
      auto const lock = std::lock_guard{mutex};
      if (phase == Phase::WaitingForServer) {
        wait_for_server.stop();
        timer = timers.soon([weak = this->weak_from_this(), id = generation] {
          if (auto const self = weak.lock()) {
            self->fail(id, {ActionFailureReason::Canceled, {}});
          }
        });
      } else if (goal_handle) {
        cancel_on_server(goal_handle);
      } else if (phase == Phase::Sent) {
        cancel_once_accepted = true;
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
          if (cancel_once_accepted) {
            cancel_on_server(goal_handle);
          }
          return;
        }
      }
      fail(id, {ActionFailureReason::Rejected, {}});
    }

    void forward_feedback(std::uint64_t id, Feedback const & feedback)
    {
      if (is_current(id)) {
        on_feedback(feedback);
      }
    }

    void finish(std::uint64_t id, typename GoalHandle::WrappedResult const & result)
    {
      switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          conclude(
            id, [this] { end_current(); },
            [this, result = result.result] { on_succeeded(*result); });
          return;
        case rclcpp_action::ResultCode::CANCELED:
          fail(id, {ActionFailureReason::Canceled, *result.result});
          return;
        case rclcpp_action::ResultCode::ABORTED:
        case rclcpp_action::ResultCode::UNKNOWN:
          break;
      }
      fail(id, {ActionFailureReason::Aborted, *result.result});
    }

    void fail(std::uint64_t id, ActionFailed<Action> failure)
    {
      conclude(
        id, [this] { end_current(); },
        [this, failure = std::move(failure)] { on_failure(failure); });
    }

    void time_out(std::uint64_t id)
    {
      auto const reason = [this] {
        auto const lock = std::lock_guard{mutex};
        return phase == Phase::Sent ? ActionFailureReason::TimedOut
                                    : ActionFailureReason::Unavailable;
      }();
      conclude(id, [this] { abandon_current(); }, [this, reason] { on_failure({reason, {}}); });
    }

    // Two misses in a row, so that a brief gap in discovery does not fail a
    // goal that is fine
    void check_server(std::uint64_t id)
    {
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          return;
        }
        if (client->action_server_is_ready()) {
          missed_checks = 0;
          return;
        }
        if (++missed_checks < 2) {
          return;
        }
      }
      conclude(
        id,
        [this] {
          end_current();
          // The client holds on to the lost goal's result request, and through
          // it the goal, until the client is destroyed
          client = make_client();
        },
        [this] { on_failure({ActionFailureReason::Unavailable, {}}); });
    }

    // Runs `end` and sends the outcome of goal `id`, if it is still the
    // current goal. A paused machine gets the outcome once it runs again,
    // unless a new goal or cancel() has made it irrelevant by then.
    template <class End>
    void conclude(std::uint64_t id, End end, std::function<void()> send_outcome)
    {
      auto ended = std::uint64_t{};
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          return;
        }
        end();
        ended = generation;
      }
      when_running([weak = this->weak_from_this(), ended, send = std::move(send_outcome)] {
        if (auto const self = weak.lock(); self && self->is_current(ended)) {
          send();
        }
      });
    }

    bool is_current(std::uint64_t id)
    {
      auto const lock = std::lock_guard{mutex};
      return id == generation;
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
      phase = Phase::None;
      goal_handle.reset();
      cancel_once_accepted = false;
      missed_checks = 0;
      wait_for_server.stop();
      for (auto const & t : {timer, watch}) {
        if (t) {
          t->cancel();
        }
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

    enum class Phase
    {
      None,
      WaitingForServer,
      Sent,
    };

    detail::Timers timers;
    std::function<typename Client::SharedPtr()> make_client;
    typename Client::SharedPtr client;
    std::function<void(Result const &)> on_succeeded;
    std::function<void(ActionFailed<Action> const &)> on_failure;
    std::function<void(Feedback const &)> on_feedback;
    std::function<void(std::function<void()>)> when_running;

    detail::Handover handover;

    std::mutex mutex;
    std::chrono::duration<double> server_timeout{0};
    detail::ServerWait wait_for_server;
    std::uint64_t generation = 0;
    Phase phase = Phase::None;
    typename GoalHandle::SharedPtr goal_handle;
    rclcpp::TimerBase::SharedPtr timer;
    rclcpp::TimerBase::SharedPtr watch;
    bool cancel_once_accepted = false;
    int missed_checks = 0;
  };

  std::weak_ptr<Core> core_;
};
}  // namespace sml_ros2

#endif  // SML_ROS2__ACTION_TRIGGER_HPP_

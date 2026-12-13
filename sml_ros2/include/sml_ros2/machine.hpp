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

#ifndef SML_ROS2__MACHINE_HPP_
#define SML_ROS2__MACHINE_HPP_

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <tuple>
#include <typeindex>
#include <unordered_map>
#include <utility>
#include <vector>

#include "boost/sml.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_timers_interface.hpp"
#include "rclcpp/timer.hpp"
#include "sml_ros2/detail/sml_types.hpp"
#include "sml_ros2/dump.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/logger.hpp"

namespace sml_ros2
{
namespace detail
{
// Lets the library's input functions hand entities to a machine without
// making that part of the machine's public interface
struct MachineAccess
{
  template <class Machine>
  static void own(Machine & machine, std::shared_ptr<void> entity)
  {
    machine.own(std::move(entity));
  }
};
}  // namespace detail

// Runs a Boost.SML state machine inside a ROS 2 node.
//
// Owns every entity it creates or is bound to, so their callbacks cannot
// outlive it. Destroying a machine while a multi-threaded executor may still
// run one of those callbacks is not safe: stop the executor first, or destroy
// the machine from within its own callback group.
template <class Fsm, class... Deps>
class Machine
{
public:
  // Works with any node exposing the standard node interfaces:
  // rclcpp::Node or rclcpp_lifecycle::LifecycleNode. No state is active until
  // start(), so entry actions can use triggers and publishers created after
  // the machine.
  template <class NodeT>
  explicit Machine(NodeT & node, Deps &... deps)
  : logger_{node.get_logger()},
    node_base_{node.get_node_base_interface()},
    node_timers_{node.get_node_timers_interface()},
    clock_{node.get_clock()},
    callback_group_{node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)},
    sml_logger_{logger_},
    deps_{deps...}
  {
  }

  Machine(Machine const &) = delete;
  Machine & operator=(Machine const &) = delete;

  // The first call enters the initial states. Every call runs the enter hooks
  // of the active states and starts processing events. Register hooks before
  // calling this.
  void start()
  {
    auto const lock = std::lock_guard{mutex_};
    if (started_) {
      return;
    }
    if (!sm_) {
      std::apply([this](Deps &... deps) { sm_.emplace(sml_logger_, deps...); }, deps_);
    }
    started_ = true;
    update_hooks();
  }

  // Stops processing events and stops state timers, without running exit
  // hooks. start() runs the enter hooks again and restarts the timers.
  void pause()
  {
    auto const lock = std::lock_guard{mutex_};
    started_ = false;
    for (auto & [state, timers] : state_timers_) {
      cancel(timers);
    }
    state_timers_.clear();
    hooked_states_.clear();
  }

  // Returns whether a transition handled the event. Safe to call from any
  // thread, and from hooks.
  template <class Event>
  bool process_event(Event const & event)
  {
    auto const lock = std::lock_guard{mutex_};
    if (!started_) {
      RCLCPP_DEBUG(logger_, "Dropped %s: machine not started", detail::type_name<Event>().c_str());
      return false;
    }
    auto const handled = sm_->process_event(event);
    if (handled) {
      last_event_ = detail::type_name<Event>();
    } else {
      RCLCPP_DEBUG(logger_, "No transition for %s", detail::type_name<Event>().c_str());
    }
    update_hooks();
    return handled;
  }

  // Whether State is active, at any level of nesting and in any region
  template <class State>
  bool is() const
  {
    auto const lock = std::lock_guard{mutex_};
    auto const states = active();
    return std::any_of(states.begin(), states.end(), [](detail::ActiveState const & state) {
      return state.id == std::type_index{typeid(State)};
    });
  }

  // Hooks see the states the machine settles in: a state entered and left
  // within one process_event fires none, and neither does a self-transition.
  template <class State>
  void on_enter(std::function<void()> fn)
  {
    hooks_[typeid(State)].on_enter.push_back(std::move(fn));
  }

  template <class State>
  void on_exit(std::function<void()> fn)
  {
    hooks_[typeid(State)].on_exit.push_back(std::move(fn));
  }

  // Calls fn after the hooks whenever the set of active states changes,
  // including on start()
  void on_states_changed(std::function<void()> fn) { on_states_changed_.push_back(std::move(fn)); }

  // Calls fn every period while State is active, first after one period
  template <class State>
  void while_in(std::chrono::nanoseconds period, std::function<void()> fn)
  {
    hooks_[typeid(State)].timers.push_back(
      [this, period, fn = std::move(fn)] { return create_timer(period, [fn] { fn(); }); });
  }

  // Sends Event once State has been active for `after`
  template <class State, class Event = Timeout<State>>
  void timeout(std::chrono::nanoseconds after)
  {
    hooks_[typeid(State)].timers.push_back([this, after] {
      return create_timer(after, [this](rclcpp::TimerBase & timer) {
        timer.cancel();
        process_event(Event{});
      });
    });
  }

  // Names of the active states, one path per region, each from the outermost
  // state to the innermost: {{"Operating", "Navigating"}, {"BatteryOk"}}
  std::vector<std::vector<std::string>> active_states() const
  {
    auto const lock = std::lock_guard{mutex_};
    auto paths = std::vector<std::vector<std::string>>{};
    if (!sm_) {
      return paths;
    }
    for (auto const & path : detail::active_paths(*sm_)) {
      auto & names = paths.emplace_back();
      for (auto const & state : path) {
        names.push_back(state.name);
      }
    }
    return paths;
  }

  // Name of the outermost transition table
  std::string const & name() const { return detail::type_name<Fsm>(); }

  // Last event that a transition handled; empty if none yet
  std::string last_event() const
  {
    auto const lock = std::lock_guard{mutex_};
    return last_event_;
  }

  std::string plantuml() const { return sml_ros2::plantuml<Fsm>(); }

  rclcpp::CallbackGroup::SharedPtr callback_group() const { return callback_group_; }

private:
  friend detail::MachineAccess;

  using Sm =
    boost::sml::sm<Fsm, boost::sml::process_queue<std::queue>, boost::sml::logger<RclcppLogger>>;

  struct Hooks
  {
    std::vector<std::function<void()>> on_enter;
    std::vector<std::function<void()>> on_exit;
    std::vector<std::function<rclcpp::TimerBase::SharedPtr()>> timers;
  };

  // Runs hooks for the difference between the states they last saw and the
  // active states: exits innermost first, then enters outermost first
  void update_hooks()
  {
    auto const now = ids(active());
    auto const before = std::exchange(hooked_states_, now);
    for (auto it = before.rbegin(); it != before.rend(); ++it) {
      if (!contains(now, *it)) {
        leave(*it);
      }
    }
    for (auto const & id : now) {
      if (!contains(before, id)) {
        enter(id);
      }
    }
    if (now != before) {
      for (auto const & fn : on_states_changed_) {
        fn();
      }
    }
  }

  std::vector<detail::ActiveState> active() const
  {
    return sm_ ? detail::active_states(*sm_) : std::vector<detail::ActiveState>{};
  }

  void enter(std::type_index state)
  {
    auto const hooks = hooks_.find(state);
    if (hooks == hooks_.end()) {
      return;
    }
    for (auto const & make_timer : hooks->second.timers) {
      state_timers_[state].push_back(make_timer());
    }
    for (auto const & fn : hooks->second.on_enter) {
      fn();
    }
  }

  void leave(std::type_index state)
  {
    if (auto const timers = state_timers_.find(state); timers != state_timers_.end()) {
      cancel(timers->second);
      state_timers_.erase(timers);
    }
    if (auto const hooks = hooks_.find(state); hooks != hooks_.end()) {
      for (auto const & fn : hooks->second.on_exit) {
        fn();
      }
    }
  }

  template <class Callback>
  rclcpp::TimerBase::SharedPtr create_timer(std::chrono::nanoseconds period, Callback callback)
  {
    return rclcpp::create_timer(
      node_base_, node_timers_, clock_, rclcpp::Duration{period}, std::move(callback),
      callback_group_);
  }

  void own(std::shared_ptr<void> entity) { entities_.push_back(std::move(entity)); }

  static std::vector<std::type_index> ids(std::vector<detail::ActiveState> const & states)
  {
    auto result = std::vector<std::type_index>{};
    for (auto const & state : states) {
      result.push_back(state.id);
    }
    return result;
  }

  static bool contains(std::vector<std::type_index> const & ids, std::type_index id)
  {
    return std::find(ids.begin(), ids.end(), id) != ids.end();
  }

  static void cancel(std::vector<rclcpp::TimerBase::SharedPtr> const & timers)
  {
    for (auto const & timer : timers) {
      timer->cancel();
    }
  }

  rclcpp::Logger logger_;
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_;
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr node_timers_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  RclcppLogger sml_logger_;
  std::tuple<Deps &...> deps_;
  std::optional<Sm> sm_;

  // Recursive, so hooks may process events
  mutable std::recursive_mutex mutex_;
  bool started_ = false;
  std::unordered_map<std::type_index, Hooks> hooks_;
  std::vector<std::type_index> hooked_states_;
  std::vector<std::function<void()>> on_states_changed_;
  std::string last_event_;

  // Declared last so the timers and entities are destroyed first, before
  // anything their callbacks use
  std::unordered_map<std::type_index, std::vector<rclcpp::TimerBase::SharedPtr>> state_timers_;
  std::vector<std::shared_ptr<void>> entities_;
};
}  // namespace sml_ros2

#endif  // SML_ROS2__MACHINE_HPP_

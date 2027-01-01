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
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <typeindex>
#include <unordered_map>
#include <utility>
#include <vector>

#include "boost/sml.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/timer.hpp"
#include "sml_ros2/detail/sml_types.hpp"
#include "sml_ros2/detail/timers.hpp"
#include "sml_ros2/diagram.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/logger.hpp"
#include "sml_ros2/state_entry.hpp"

namespace sml_ros2
{
namespace detail
{
// Outlives the machine, so a callback that runs during or after its
// destruction can still find out that it is closed
struct Lifeline
{
  // Recursive, so hooks and actions may process events
  std::recursive_mutex mutex;
  bool closed = false;
};

// The machine as the callbacks of its entities see it. A callback may run on
// another thread while the machine is destroyed: use() then waits, or does
// nothing once the machine is closed, so it never reaches a machine that is
// gone.
template <class M>
class MachineRef
{
public:
  MachineRef(std::shared_ptr<Lifeline> lifeline, M & machine)
  : lifeline_{std::move(lifeline)}, machine_{&machine}
  {
  }

  // Returns f(machine), or a value-initialised result once the machine is
  // closed
  template <class F>
  std::invoke_result_t<F &, M &> use(F f) const
  {
    auto const lock = std::lock_guard{lifeline_->mutex};
    if (lifeline_->closed) {
      return std::invoke_result_t<F &, M &>();
    }
    return f(*machine_);
  }

private:
  std::shared_ptr<Lifeline> lifeline_;
  M * machine_;
};

// Sets a flag for the length of a scope
class ScopedFlag
{
public:
  explicit ScopedFlag(bool & flag) : flag_{flag}, before_{std::exchange(flag, true)} {}
  ~ScopedFlag() { flag_ = before_; }

  ScopedFlag(ScopedFlag const &) = delete;
  ScopedFlag & operator=(ScopedFlag const &) = delete;

private:
  bool & flag_;
  bool before_;
};

// What the library's inputs and triggers need from a machine, without making
// it part of its public interface
struct MachineAccess
{
  template <class Machine>
  static void own(Machine & machine, std::shared_ptr<void> entity)
  {
    machine.own(std::move(entity));
  }

  // Runs fn now, or once a machine that is not running is started
  template <class Machine>
  static void when_running(Machine & machine, std::function<void()> fn)
  {
    machine.when_running(std::move(fn));
  }

  // Calls fn whenever the machine is reset
  template <class Machine>
  static void on_reset(Machine & machine, std::function<void()> fn)
  {
    machine.on_reset(std::move(fn));
  }

  template <class Machine>
  static MachineRef<Machine> ref(Machine & machine)
  {
    return {machine.lifeline_, machine};
  }
};
}  // namespace detail

namespace detail
{
// Also keeps the states that transitions left, which a look at the active
// states cannot tell when they were entered again
class TransitionLogger : public RclcppLogger
{
public:
  using RclcppLogger::RclcppLogger;

  template <class SM, class TSrcState, class TDstState>
  void log_state_change(TSrcState const & src, TDstState const & dst)
  {
    RclcppLogger::log_state_change<SM>(src, dst);
    left.emplace_back(typeid(typename SubMachine<typename TSrcState::type>::type));
  }

  std::vector<std::type_index> left;
};
}  // namespace detail

// Runs a Boost.SML state machine inside a ROS 2 node.
//
// Owns every entity it creates or is bound to. Their callbacks reach the
// machine through a MachineRef, so the machine can be destroyed while a
// multi-threaded executor is still running one of them.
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
    clock_{node.get_clock()},
    callback_group_{node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)},
    timers_{node, callback_group_},
    sml_logger_{logger_},
    deps_{deps...}
  {
  }

  Machine(Machine const &) = delete;
  Machine & operator=(Machine const &) = delete;

  ~Machine() { close(); }

  // Enters the initial states, or after pause() carries on in the states that
  // were active. Runs the enter hooks of the active states, then handles the
  // call outcomes that came in during the pause. Register hooks before calling
  // this.
  void start()
  {
    auto const lock = std::lock_guard{lifeline_->mutex};
    if (started_ || lifeline_->closed) {
      return;
    }
    if (!sm_) {
      auto const in_transition = detail::ScopedFlag{in_transition_};
      std::apply([this](Deps &... deps) { sm_.emplace(sml_logger_, deps...); }, deps_);
      record_entries("");
    }
    started_ = true;
    update_hooks();
    for (auto & fn : std::exchange(held_, {})) {
      when_running(std::move(fn));
    }
  }

  // Stops the machine and forgets its states, so that the next start() begins
  // at the initial states. Calls and goals it still waits for are cancelled,
  // and a goal it is serving is aborted. Runs no exit actions or hooks, and
  // leaves the dependencies as they are.
  //
  // Throws std::logic_error when called from a table action, as the
  // transition is still under way.
  void reset()
  {
    auto const lock = std::lock_guard{lifeline_->mutex};
    if (in_transition_) {
      throw std::logic_error{"A state machine cannot be reset from one of its own actions"};
    }
    if (lifeline_->closed) {
      return;
    }
    pause();
    for (auto const & fn : on_reset_) {
      fn();
    }
    held_.clear();
    last_event_.clear();
    entries_.clear();
    if (sm_) {
      sm_.reset();
      notify_states_changed();
    }
  }

  // Stops processing events and stops state timers, without running exit
  // hooks. start() runs the enter hooks again and restarts the timers.
  //
  // Inputs are dropped while paused. Outcomes of service calls and action
  // goals are held until start() instead, as the machine may be in a state
  // that waits for one.
  void pause()
  {
    auto const lock = std::lock_guard{lifeline_->mutex};
    started_ = false;
    reentered_states_.clear();
    for (auto & [state, timers] : state_timers_) {
      cancel(timers);
    }
    state_timers_.clear();
    hooked_states_.clear();
  }

  // Stops the machine for good, without running exit hooks. Waits for any
  // callback that is using the machine, on any thread, and makes every later
  // one do nothing.
  //
  // The destructor closes the machine too, but by then the node's members
  // declared after it are gone. A node whose outputs use such members, like
  // triggers, calls this first thing in its destructor, so that no action
  // runs on a half-destroyed node.
  void close()
  {
    auto const lock = std::lock_guard{lifeline_->mutex};
    lifeline_->closed = true;
    pause();
  }

  // Returns whether a transition handled the event. Safe to call from any
  // thread, and from hooks.
  template <class Event>
  bool process_event(Event const & event)
  {
    auto const lock = std::lock_guard{lifeline_->mutex};
    if (!started_) {
      RCLCPP_DEBUG(logger_, "Dropped %s: machine not started", detail::type_name<Event>().c_str());
      return false;
    }
    sml_logger_.left.clear();
    auto const handled = [this, &event] {
      auto const in_transition = detail::ScopedFlag{in_transition_};
      return sm_->process_event(event);
    }();
    if (handled) {
      last_event_ = detail::type_name<Event>();
      record_entries(last_event_);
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
    auto const lock = std::lock_guard{lifeline_->mutex};
    auto const states = active();
    return std::any_of(states.begin(), states.end(), [](detail::ActiveState const & state) {
      return state.id == std::type_index{typeid(State)};
    });
  }

  // Hooks see the states the machine settles in: a state entered and left
  // within one process_event fires none. A state that was left and entered
  // again, as in a self-transition, fires its exit and then its enter hooks.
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
  // including on start() and reset()
  void on_states_changed(std::function<void()> fn) { on_states_changed_.push_back(std::move(fn)); }

  // Calls fn every period while State is active, first after one period.
  // Durations are in seconds, so both `500ms` and
  // `std::chrono::duration<double>{0.5}` work.
  template <class State>
  void while_in(std::chrono::duration<double> period, std::function<void()> fn)
  {
    hooks_[typeid(State)].timers.push_back([this, period, fn = std::move(fn)] {
      return timers_.every(period, [ref = detail::MachineAccess::ref(*this), fn] {
        ref.use([&fn](Machine &) { fn(); });
      });
    });
  }

  // Sends Event once State has been active for `after`
  template <class State, class Event = Timeout<State>>
  void timeout(std::chrono::duration<double> after)
  {
    hooks_[typeid(State)].timers.push_back([this, after] {
      return timers_.after(after, [ref = detail::MachineAccess::ref(*this)] {
        ref.use([](Machine & machine) { machine.process_event(Event{}); });
      });
    });
  }

  // The active innermost state of each region, with the composite states it is
  // in: {"Operating/Navigating", "BatteryOk"}
  std::vector<std::string> active_states() const
  {
    auto const lock = std::lock_guard{lifeline_->mutex};
    auto states = std::vector<std::string>{};
    if (sm_) {
      for (auto const & path : detail::active_paths(*sm_)) {
        states.push_back(detail::join(path));
      }
    }
    return states;
  }

  // How each active state was entered, region by region and composite states
  // before the states in them
  std::vector<StateEntry> entries() const
  {
    auto const lock = std::lock_guard{lifeline_->mutex};
    return entries_;
  }

  // Name of the outermost transition table
  std::string const & name() const { return detail::type_name<Fsm>(); }

  // Last event that a transition handled; empty if none yet
  std::string last_event() const
  {
    auto const lock = std::lock_guard{lifeline_->mutex};
    return last_event_;
  }

  Diagram diagram() const { return sml_ros2::diagram<Fsm>(); }

  rclcpp::CallbackGroup::SharedPtr callback_group() const { return callback_group_; }

private:
  friend detail::MachineAccess;

  using Sm = boost::sml::sm<
    Fsm, boost::sml::process_queue<std::queue>, boost::sml::logger<detail::TransitionLogger>>;

  struct Hooks
  {
    std::vector<std::function<void()>> on_enter;
    std::vector<std::function<void()>> on_exit;
    std::vector<std::function<rclcpp::TimerBase::SharedPtr()>> timers;
  };

  // Runs hooks until they have seen every active state, and no others. Hooks
  // may process events themselves; the update under way then picks up the
  // states that result.
  void update_hooks()
  {
    if (updating_hooks_) {
      return;
    }
    auto const updating = detail::ScopedFlag{updating_hooks_};
    while (update_next_state()) {
      while (update_next_state()) {
      }
      notify_states_changed();
    }
  }

  // Runs the hooks of one state that was left or entered, and returns whether
  // there was one. Exits go first, innermost first, then enters, outermost
  // first.
  bool update_next_state()
  {
    if (!started_) {
      return false;
    }
    auto const now = ids(active());
    auto const left = std::find_if(
      hooked_states_.rbegin(), hooked_states_.rend(), [this, &now](std::type_index id) {
        return !contains(now, id) || contains(reentered_states_, id);
      });
    if (left != hooked_states_.rend()) {
      auto const state = *left;
      hooked_states_.erase(std::next(left).base());
      reentered_states_.erase(
        std::remove(reentered_states_.begin(), reentered_states_.end(), state),
        reentered_states_.end());
      leave(state);
      return true;
    }
    auto const entered = std::find_if(
      now.begin(), now.end(), [this](std::type_index id) { return !contains(hooked_states_, id); });
    if (entered != now.end()) {
      hooked_states_.push_back(*entered);
      enter(*entered);
      return true;
    }
    return false;
  }

  void notify_states_changed()
  {
    for (auto const & fn : on_states_changed_) {
      fn();
    }
  }

  void record_entries(std::string const & event)
  {
    auto paths = std::vector<std::string>{};
    auto reentered = std::vector<std::string>{};
    for (auto const & path : detail::active_paths(*sm_)) {
      paths.push_back(detail::join(path));
      // With a state, the states in it are left and entered too
      auto const first = std::find_if(path.begin(), path.end(), [this](auto const & state) {
        return contains(sml_logger_.left, state.id);
      });
      for (auto state = first; state != path.end(); ++state) {
        reentered.push_back(detail::join({path.begin(), std::next(state)}));
        if (contains(hooked_states_, state->id) && !contains(reentered_states_, state->id)) {
          reentered_states_.push_back(state->id);
        }
      }
    }
    entries_ = detail::update_entries(entries_, paths, reentered, event, clock_->now());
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

  void own(std::shared_ptr<void> entity) { entities_.push_back(std::move(entity)); }

  void when_running(std::function<void()> fn)
  {
    if (started_) {
      fn();
    } else {
      held_.push_back(std::move(fn));
    }
  }

  void on_reset(std::function<void()> fn) { on_reset_.push_back(std::move(fn)); }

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
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  detail::Timers timers_;
  detail::TransitionLogger sml_logger_;
  std::tuple<Deps &...> deps_;
  std::optional<Sm> sm_;

  std::shared_ptr<detail::Lifeline> lifeline_ = std::make_shared<detail::Lifeline>();
  bool started_ = false;
  bool in_transition_ = false;
  bool updating_hooks_ = false;
  std::unordered_map<std::type_index, Hooks> hooks_;
  // States whose enter hooks have run, and whose exit hooks have not
  std::vector<std::type_index> hooked_states_;
  // Those of them that were left and entered again since
  std::vector<std::type_index> reentered_states_;
  std::vector<std::function<void()>> on_states_changed_;
  std::vector<std::function<void()>> on_reset_;
  // Call outcomes waiting for start()
  std::vector<std::function<void()>> held_;
  std::string last_event_;
  std::vector<StateEntry> entries_;

  // Declared last so the timers and entities are destroyed first, before
  // anything their callbacks use
  std::unordered_map<std::type_index, std::vector<rclcpp::TimerBase::SharedPtr>> state_timers_;
  std::vector<std::shared_ptr<void>> entities_;
};
}  // namespace sml_ros2

#endif  // SML_ROS2__MACHINE_HPP_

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

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "boost/sml.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros_fixture.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/machine.hpp"
#include "test_fsm.hpp"

namespace
{
using namespace std::chrono_literals;
using namespace test_fsm;  // NOLINT(build/namespaces)

using Machine = sml_ros2::Machine<Fsm, Context>;
using Names = std::vector<std::string>;

class MachineTest : public test_support::RosTest
{
protected:
  Context context_;
  Machine machine_{*node_, context_};
  std::vector<std::string> log_;
};

TEST_F(MachineTest, EntersTheInitialStateOnStartNotOnConstruction)
{
  auto const active_before_start = machine_.active_states();
  auto const entries_before_start = context_.idle_entries;

  machine_.start();

  EXPECT_TRUE(active_before_start.empty());
  EXPECT_EQ(entries_before_start, 0);
  EXPECT_TRUE(machine_.is<Idle>());
  EXPECT_EQ(context_.idle_entries, 1);
}

TEST_F(MachineTest, DropsEventsUntilStarted)
{
  auto const handled = machine_.process_event(Go{});

  EXPECT_FALSE(handled);
}

TEST_F(MachineTest, RestartingAfterPauseDoesNotReenterTheInitialState)
{
  machine_.start();
  machine_.process_event(Go{});
  machine_.pause();

  machine_.start();

  EXPECT_TRUE(machine_.is<Driving>());
  EXPECT_EQ(context_.idle_entries, 1);
}

TEST_F(MachineTest, StartingAfterResetBeginsAtTheInitialState)
{
  machine_.start();
  machine_.process_event(Go{});

  machine_.reset();
  auto const active_after_reset = machine_.active_states();
  machine_.start();

  EXPECT_TRUE(active_after_reset.empty());
  EXPECT_TRUE(machine_.is<Idle>());
  EXPECT_EQ(context_.idle_entries, 2);
}

TEST_F(MachineTest, CanBeRestartedFromAHook)
{
  machine_.on_enter<Moving>([this] {
    machine_.reset();
    machine_.start();
  });
  machine_.on_enter<Driving>([this] { log_.push_back("enter Driving"); });
  machine_.start();

  machine_.process_event(Go{});

  EXPECT_TRUE(machine_.is<Idle>());
  EXPECT_TRUE(log_.empty());
}

TEST_F(MachineTest, RefusesToBeResetFromAnAction)
{
  struct ResettingFsm
  {
    auto operator()() const
    {
      auto const run = [](std::function<void()> & action) { action(); };
      return boost::sml::make_transition_table(
        *boost::sml::state<Idle> + boost::sml::event<Ping> / run);
    }
  };
  using Resetting = sml_ros2::Machine<ResettingFsm, std::function<void()>>;
  auto machine = std::unique_ptr<Resetting>{};
  auto action = std::function<void()>{[&machine] { machine->reset(); }};
  machine = std::make_unique<Resetting>(*node_, action);
  machine->start();

  EXPECT_THROW(machine->process_event(Ping{}), std::logic_error);
}

TEST_F(MachineTest, ReturnsWhetherATransitionHandledTheEvent)
{
  machine_.start();

  auto const unhandled = machine_.process_event(Stop{});
  auto const handled = machine_.process_event(Go{});

  EXPECT_FALSE(unhandled);
  EXPECT_TRUE(handled);
}

TEST_F(MachineTest, PassesDependenciesToActions)
{
  machine_.start();

  machine_.process_event(Ping{});

  EXPECT_EQ(context_.pings, 1);
}

TEST_F(MachineTest, ReportsNestedStatesOuterFirst)
{
  machine_.start();

  machine_.process_event(Go{});

  EXPECT_EQ(machine_.active_states(), (Names{"Moving/Driving"}));
  EXPECT_TRUE(machine_.is<Moving>());
  EXPECT_TRUE(machine_.is<Driving>());
  EXPECT_FALSE(machine_.is<Idle>());
}

TEST_F(MachineTest, RemembersHowEachActiveStateWasEntered)
{
  machine_.start();
  auto const at_start = machine_.entries();

  machine_.process_event(Go{});
  auto const moving = machine_.entries();
  machine_.process_event(Again{});
  auto const after_self_transition = machine_.entries();

  ASSERT_EQ(at_start.size(), 1U);
  EXPECT_EQ(at_start[0].state, "Idle");
  EXPECT_EQ(at_start[0].source, "");
  EXPECT_EQ(at_start[0].event, "");
  ASSERT_EQ(moving.size(), 2U);
  EXPECT_EQ(moving[0].state, "Moving");
  EXPECT_EQ(moving[0].source, "Idle");
  EXPECT_EQ(moving[0].event, "Go");
  EXPECT_GE(moving[0].since, at_start[0].since);
  // The initial state of Moving, so it came from nowhere in there
  EXPECT_EQ(moving[1].state, "Moving/Driving");
  EXPECT_EQ(moving[1].source, "");
  EXPECT_EQ(moving[1].event, "Go");
  EXPECT_EQ(after_self_transition[0].since, moving[0].since);
  EXPECT_EQ(after_self_transition[1].source, "Moving/Driving");
  EXPECT_EQ(after_self_transition[1].event, "Again");
}

TEST_F(MachineTest, StartRunsEnterHooksOfTheInitialState)
{
  machine_.on_enter<Idle>([this] { log_.push_back("enter Idle"); });

  machine_.start();

  EXPECT_EQ(log_, (std::vector<std::string>{"enter Idle"}));
}

TEST_F(MachineTest, RunsExitHooksInnermostFirstThenEnterHooksOutermostFirst)
{
  machine_.on_exit<Idle>([this] { log_.push_back("exit Idle"); });
  machine_.on_enter<Moving>([this] { log_.push_back("enter Moving"); });
  machine_.on_enter<Driving>([this] { log_.push_back("enter Driving"); });
  machine_.on_exit<Driving>([this] { log_.push_back("exit Driving"); });
  machine_.on_exit<Moving>([this] { log_.push_back("exit Moving"); });
  machine_.start();

  machine_.process_event(Go{});
  machine_.process_event(Stop{});

  EXPECT_EQ(
    log_, (std::vector<std::string>{
            "exit Idle", "enter Moving", "enter Driving", "exit Driving", "exit Moving"}));
}

TEST_F(MachineTest, RunsNoHooksOrTimersOfAStateThatAnEarlierHookLeft)
{
  auto calls = 0;
  machine_.on_enter<Moving>([this] { machine_.process_event(Stop{}); });
  machine_.on_enter<Driving>([this] { log_.push_back("enter Driving"); });
  machine_.while_in<Driving>(10ms, [&calls] { ++calls; });
  machine_.start();

  machine_.process_event(Go{});
  spin_for(50ms);

  EXPECT_TRUE(machine_.is<Idle>());
  EXPECT_TRUE(log_.empty());
  EXPECT_EQ(calls, 0);
}

TEST_F(MachineTest, RunsEveryEnterHookOfAStateBeforeItsExitHooks)
{
  machine_.on_enter<Idle>([this] { machine_.process_event(Go{}); });
  machine_.on_enter<Idle>([this] { log_.push_back("enter Idle"); });
  machine_.on_exit<Idle>([this] { log_.push_back("exit Idle"); });

  machine_.start();

  EXPECT_EQ(log_, (std::vector<std::string>{"enter Idle", "exit Idle"}));
}

TEST_F(MachineTest, SelfTransitionLeavesTheStateAndEntersItAgain)
{
  machine_.on_enter<Driving>([this] { log_.push_back("enter Driving"); });
  machine_.on_exit<Driving>([this] { log_.push_back("exit Driving"); });
  machine_.start();
  machine_.process_event(Go{});
  log_.clear();

  auto const handled = machine_.process_event(Again{});

  EXPECT_TRUE(handled);
  EXPECT_EQ(log_, (std::vector<std::string>{"exit Driving", "enter Driving"}));
}

TEST_F(MachineTest, SelfTransitionOfACompositeStateAlsoReentersTheStateInIt)
{
  machine_.on_exit<Moving>([this] { log_.push_back("exit Moving"); });
  machine_.on_exit<Driving>([this] { log_.push_back("exit Driving"); });
  machine_.on_enter<Moving>([this] { log_.push_back("enter Moving"); });
  machine_.on_enter<Driving>([this] { log_.push_back("enter Driving"); });
  machine_.start();
  machine_.process_event(Go{});
  log_.clear();

  machine_.process_event(Restart{});

  EXPECT_EQ(
    log_,
    (std::vector<std::string>{"exit Driving", "exit Moving", "enter Moving", "enter Driving"}));
}

TEST_F(MachineTest, InternalTransitionRunsNoHooks)
{
  machine_.on_enter<Idle>([this] { log_.push_back("enter Idle"); });
  machine_.on_exit<Idle>([this] { log_.push_back("exit Idle"); });
  machine_.start();
  log_.clear();

  auto const handled = machine_.process_event(Ping{});

  EXPECT_TRUE(handled);
  EXPECT_TRUE(log_.empty());
}

// As for a watchdog: every message restarts the timeout
TEST_F(MachineTest, SelfTransitionRestartsTheTimeoutOfItsStateOnly)
{
  machine_.timeout<Driving, Stop>(150ms);
  machine_.start();
  machine_.process_event(Go{});

  for (auto i = 0; i < 6; ++i) {
    spin_for(50ms);
    machine_.process_event(Again{});
  }
  auto const kept_driving = machine_.is<Driving>();
  spin_until([this] { return machine_.is<Idle>(); });

  EXPECT_TRUE(kept_driving);
  EXPECT_TRUE(machine_.is<Idle>());
}

TEST_F(MachineTest, SelfTransitionKeepsTheTimeoutOfTheCompositeStateAroundIt)
{
  machine_.timeout<Moving, Stop>(150ms);
  machine_.start();
  machine_.process_event(Go{});

  for (auto i = 0; i < 6; ++i) {
    spin_for(50ms);
    machine_.process_event(Again{});
  }

  EXPECT_TRUE(machine_.is<Idle>());
}

TEST_F(MachineTest, WhileInRunsPeriodicallyOnlyWhileTheStateIsActive)
{
  auto calls = 0;
  machine_.while_in<Idle>(10ms, [&calls] { ++calls; });
  machine_.start();
  spin_until([&calls] { return calls >= 2; });
  ASSERT_GE(calls, 2);

  machine_.process_event(Go{});
  calls = 0;
  spin_for(50ms);

  EXPECT_EQ(calls, 0);
}

TEST_F(MachineTest, TimeoutSendsItsEventOnce)
{
  machine_.timeout<Idle, Ping>(10ms);

  machine_.start();
  spin_for(100ms);

  EXPECT_EQ(context_.pings, 1);
}

TEST_F(MachineTest, TakesDurationsAsFractionalSeconds)
{
  machine_.timeout<Idle, Go>(std::chrono::duration<double>{0.02});
  machine_.start();

  spin_until([this] { return machine_.is<Moving>(); });

  EXPECT_TRUE(machine_.is<Moving>());
}

TEST_F(MachineTest, TimeoutIsCancelledWhenTheStateIsLeft)
{
  machine_.timeout<Idle, Ping>(30ms);
  machine_.start();

  machine_.process_event(Go{});
  spin_for(100ms);

  EXPECT_EQ(context_.pings, 0);
}

TEST_F(MachineTest, PauseDropsEventsAndStopsStateTimers)
{
  machine_.timeout<Idle, Ping>(30ms);
  machine_.start();

  machine_.pause();
  auto const handled = machine_.process_event(Go{});
  spin_for(100ms);

  EXPECT_FALSE(handled);
  EXPECT_EQ(context_.pings, 0);
}

TEST_F(MachineTest, KeepsBoundInputsAlive)
{
  sml_ros2::bind_timer(machine_, *node_, 10ms);
  machine_.start();

  spin_until([this] { return context_.ticks > 0; });

  EXPECT_GT(context_.ticks, 0);
}
TEST_F(MachineTest, CloseStopsTheMachineForGood)
{
  machine_.timeout<Idle, Ping>(30ms);
  machine_.start();

  machine_.close();
  machine_.start();
  auto const handled = machine_.process_event(Go{});
  spin_for(100ms);

  EXPECT_FALSE(handled);
  EXPECT_EQ(context_.pings, 0);
}

// Destroys machines while another thread runs their callbacks. A callback
// that reached a destroyed machine would be a use after free, which
// AddressSanitizer reports reliably and a plain build only sometimes crashes
// on.
TEST_F(MachineTest, CanBeDestroyedWhileAnotherThreadRunsItsCallbacks)
{
  auto const node = std::make_shared<rclcpp::Node>("teardown");
  auto executor = rclcpp::executors::MultiThreadedExecutor{rclcpp::ExecutorOptions{}, 4};
  executor.add_node(node);
  auto spinner = std::thread{[&executor] { executor.spin(); }};

  for (auto i = 0; i < 100; ++i) {
    auto context = Context{};
    auto machine = std::make_unique<Machine>(*node, context);
    sml_ros2::bind_timer(*machine, *node, 1ms);
    machine->timeout<Idle, Ping>(1ms);
    machine->start();
    std::this_thread::sleep_for(3ms);
    machine.reset();
  }

  executor.cancel();
  spinner.join();
}

class RegionsTest : public MachineTest
{
protected:
  sml_ros2::Machine<Robot> robot_{*node_};
};

TEST_F(RegionsTest, ReportsOnePathPerRegion)
{
  robot_.start();

  robot_.process_event(Go{});

  EXPECT_EQ(robot_.active_states(), (Names{"Moving/Driving", "BatteryOk"}));
  EXPECT_TRUE(robot_.is<Driving>());
  EXPECT_TRUE(robot_.is<BatteryOk>());
}

TEST_F(RegionsTest, RemembersTheSourceOfAStateInItsOwnRegion)
{
  robot_.start();
  robot_.process_event(Go{});

  robot_.process_event(BatteryLow{});

  auto const entries = robot_.entries();
  ASSERT_EQ(entries.size(), 2U);
  EXPECT_EQ(entries[0].state, "Idle");
  EXPECT_EQ(entries[0].source, "Moving");
  EXPECT_EQ(entries[1].state, "BatteryCritical");
  EXPECT_EQ(entries[1].source, "BatteryOk");
}

TEST_F(RegionsTest, RunsTheHooksOfEveryRegionAnEventChanges)
{
  robot_.on_exit<Moving>([this] { log_.push_back("exit Moving"); });
  robot_.on_exit<BatteryOk>([this] { log_.push_back("exit BatteryOk"); });
  robot_.on_enter<Idle>([this] { log_.push_back("enter Idle"); });
  robot_.on_enter<BatteryCritical>([this] { log_.push_back("enter BatteryCritical"); });
  robot_.start();
  robot_.process_event(Go{});
  log_.clear();

  robot_.process_event(BatteryLow{});

  // Exits before entries; the order between regions is not specified
  ASSERT_EQ(log_.size(), 4U);
  auto exits = std::vector<std::string>{log_[0], log_[1]};
  auto entries = std::vector<std::string>{log_[2], log_[3]};
  std::sort(exits.begin(), exits.end());
  std::sort(entries.begin(), entries.end());
  EXPECT_EQ(exits, (std::vector<std::string>{"exit BatteryOk", "exit Moving"}));
  EXPECT_EQ(entries, (std::vector<std::string>{"enter BatteryCritical", "enter Idle"}));
}
}  // namespace

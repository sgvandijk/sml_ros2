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

#include <chrono>
#include <memory>
#include <optional>

#include "boost/sml.hpp"
#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_fixture.hpp"
#include "sml_ros2/action_trigger.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/fake_servers.hpp"
#include "sml_ros2/inspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2/service_trigger.hpp"
#include "sml_ros2_interfaces/msg/state_machine_status.hpp"
#include "std_srvs/srv/trigger.hpp"

// What pausing a lifecycle node's machine does to the calls it has made

namespace
{
using Fibonacci = example_interfaces::action::Fibonacci;
using Trigger = std_srvs::srv::Trigger;

struct Asking
{
};
struct Counting
{
};
struct Done
{
};
struct Failed
{
};

class Outputs
{
public:
  virtual ~Outputs() = default;
  virtual void ask() = 0;
  virtual void count() = 0;
};

// Calls a service, then an action
struct Fsm
{
  auto operator()() const
  {
    using boost::sml::_;
    using boost::sml::event;
    using boost::sml::on_entry;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Asking> + on_entry<_> / [](Outputs & outputs) { outputs.ask(); },
      state<Asking> + event<sml_ros2::ServiceResponse<Trigger>> = state<Counting>,
      state<Counting> + on_entry<_> / [](Outputs & outputs) { outputs.count(); },
      state<Counting> + event<sml_ros2::ActionSucceeded<Fibonacci>> = state<Done>,
      state<Counting> + event<sml_ros2::ActionFailed<Fibonacci>> = state<Failed>
    );
    // clang-format on
  }
};

class Caller : public rclcpp_lifecycle::LifecycleNode, public Outputs
{
public:
  Caller() : LifecycleNode{"caller"} {}
  ~Caller() override { machine_.close(); }

  void ask() override { ask_.call(Trigger::Request{}); }
  void count() override { count_.send(Fibonacci::Goal{}); }

  sml_ros2::Machine<Fsm, Outputs> machine_{*this, *this};
  sml_ros2::ServiceTrigger<Trigger> ask_{machine_, *this, "ask"};
  sml_ros2::ActionTrigger<Fibonacci> count_{machine_, *this, "count"};
};

class PauseTest : public test_support::RosTest
{
protected:
  void SetUp() override
  {
    RosTest::SetUp();
    executor_.add_node(caller_->get_node_base_interface());
    spin_until([this] { return caller_->ask_.is_ready() && caller_->count_.is_ready(); });
  }

  void start_counting()
  {
    machine_.start();
    spin_until([this] { return machine_.is<Counting>() && !counter_.goals().empty(); });
    ASSERT_TRUE(machine_.is<Counting>());
  }

  sml_ros2::FakeService<Trigger> answerer_{*node_, "ask"};
  sml_ros2::FakeActionServer<Fibonacci> counter_{*node_, "count"};
  std::shared_ptr<Caller> caller_ = std::make_shared<Caller>();
  sml_ros2::Machine<Fsm, Outputs> & machine_ = caller_->machine_;
};

TEST_F(PauseTest, HandlesAResponseFromDuringThePauseOnceStartedAgain)
{
  machine_.start();
  machine_.pause();
  spin_for(std::chrono::milliseconds{200});
  ASSERT_EQ(answerer_.requests().size(), 1U);
  auto const waited = machine_.is<Asking>();

  machine_.start();

  EXPECT_TRUE(waited);
  EXPECT_TRUE(machine_.is<Counting>());
}

TEST_F(PauseTest, HandlesAnActionResultFromDuringThePauseOnceStartedAgain)
{
  start_counting();
  machine_.pause();
  counter_.succeed(Fibonacci::Result{});
  spin_for(std::chrono::milliseconds{200});
  auto const waited = machine_.is<Counting>();

  machine_.start();

  EXPECT_TRUE(waited);
  EXPECT_TRUE(machine_.is<Done>());
}

TEST_F(PauseTest, DropsAnOutcomeFromDuringThePauseThatANewCallReplaced)
{
  start_counting();
  machine_.pause();
  counter_.succeed(Fibonacci::Result{});
  spin_for(std::chrono::milliseconds{200});

  caller_->count();
  machine_.start();

  EXPECT_TRUE(machine_.is<Counting>());
}

TEST_F(PauseTest, ResetCancelsTheCallsOfTheMachine)
{
  start_counting();

  machine_.reset();
  spin_until([this] { return counter_.cancel_requests() > 0; });

  EXPECT_EQ(counter_.cancel_requests(), 1);
}

TEST_F(PauseTest, ResetDropsOutcomesFromDuringThePause)
{
  machine_.start();
  machine_.pause();
  spin_for(std::chrono::milliseconds{200});
  ASSERT_EQ(answerer_.requests().size(), 1U);

  machine_.reset();
  machine_.start();
  auto const asks_again = machine_.is<Asking>();
  spin_until([this] { return machine_.is<Counting>(); });

  EXPECT_TRUE(asks_again);
  EXPECT_TRUE(machine_.is<Counting>());
  EXPECT_EQ(answerer_.requests().size(), 2U);
}

TEST_F(PauseTest, ShowsThatTheMachineWasResetWhileTheNodeIsInactive)
{
  using Status = sml_ros2_interfaces::msg::StateMachineStatus;
  sml_ros2::enable_inspection(machine_, *caller_);
  auto last = std::optional<Status>{};
  auto const subscription = node_->create_subscription<Status>(
    "caller/state_machine/state", rclcpp::QoS{1}.transient_local(),
    [&last](Status const & status) { last = status; });
  machine_.start();
  spin_until([&last] { return last && !last->active_states.empty(); });
  auto const shown = last.has_value();

  machine_.reset();
  spin_until([&last] { return last && last->active_states.empty(); });

  ASSERT_TRUE(shown);
  EXPECT_TRUE(last->active_states.empty());
}
}  // namespace

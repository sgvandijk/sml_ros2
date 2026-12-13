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

#include <any>
#include <chrono>
#include <functional>
#include <memory>
#include <vector>

#include "example_interfaces/action/fibonacci.hpp"
#include "fake_machine.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sml_ros2/action_trigger.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/fake_servers.hpp"
#include "sml_ros2/service_trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace
{
using namespace std::chrono_literals;
using Fibonacci = example_interfaces::action::Fibonacci;
using std_srvs::srv::SetBool;

Fibonacci::Goal goal(int order) { return Fibonacci::Goal{}.set__order(order); }

class FakeServersTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override { executor_.add_node(node_); }

  void spin_until(std::function<bool()> const & done, std::chrono::milliseconds limit = 5s)
  {
    auto const deadline = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(5ms);
    }
  }

  // Sends a goal once the trigger sees the server, and waits for it to arrive
  void send_and_wait(
    sml_ros2::ActionTrigger<Fibonacci> & trigger, sml_ros2::FakeActionServer<Fibonacci> & server)
  {
    spin_until([&trigger] { return trigger.is_ready(); });
    trigger.send(goal(3));
    spin_until([&server] { return !server.goals().empty(); });
  }

  rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("fake_servers_test");
  rclcpp::executors::SingleThreadedExecutor executor_;
  test_fakes::FakeMachine machine_{
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)};
};

TEST_F(FakeServersTest, ActionServerRecordsGoalsAndLetsTheTestEndThem)
{
  auto server = sml_ros2::FakeActionServer<Fibonacci>{*node_, "fibonacci"};
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  send_and_wait(trigger, server);

  server.succeed(Fibonacci::Result{}.set__sequence({0, 1, 1}));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(server.goals().size(), 1U);
  EXPECT_EQ(server.goals().front().order, 3);
  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ActionSucceeded<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.result.sequence, (std::vector<int>{0, 1, 1}));
}

TEST_F(FakeServersTest, ActionServerRejectsGoalsWhenTold)
{
  auto server = sml_ros2::FakeActionServer<Fibonacci>{*node_, "fibonacci"};
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  server.reject_goals();

  send_and_wait(trigger, server);
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  EXPECT_NO_THROW(std::any_cast<sml_ros2::ActionRejected<Fibonacci>>(machine_.events.front()));
}

TEST_F(FakeServersTest, ActionServerCountsCancelRequests)
{
  auto server = sml_ros2::FakeActionServer<Fibonacci>{*node_, "fibonacci"};
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  send_and_wait(trigger, server);

  trigger.cancel();
  spin_until([&server] { return server.cancel_requests() > 0; });

  EXPECT_EQ(server.cancel_requests(), 1);
}

TEST_F(FakeServersTest, ActionServerCannotEndAGoalBeforeAcceptingOne)
{
  auto server = sml_ros2::FakeActionServer<Fibonacci>{*node_, "fibonacci"};

  EXPECT_THROW(server.succeed(Fibonacci::Result{}), std::logic_error);
}

TEST_F(FakeServersTest, ServiceRecordsRequestsAndAnswersWithItsResponse)
{
  auto service =
    sml_ros2::FakeService<SetBool>{*node_, "power", SetBool::Response{}.set__success(true)};
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  spin_until([&trigger] { return trigger.is_ready(); });

  trigger.call(SetBool::Request{}.set__data(true));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(service.requests().size(), 1U);
  EXPECT_TRUE(service.requests().front().data);
  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ServiceResponse<SetBool> const &>(machine_.events.front());
  EXPECT_TRUE(event.response.success);
}

TEST_F(FakeServersTest, ServiceThatStoppedRespondingLetsTheCallTimeOut)
{
  auto service = sml_ros2::FakeService<SetBool>{*node_, "power"};
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  spin_until([&trigger] { return trigger.is_ready(); });
  service.stop_responding();

  trigger.call(SetBool::Request{}, 100ms);
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  EXPECT_NO_THROW(std::any_cast<sml_ros2::ServiceTimedOut<SetBool>>(machine_.events.front()));
}
}  // namespace

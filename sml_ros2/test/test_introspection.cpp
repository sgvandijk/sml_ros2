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
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2_interfaces/msg/state_machine_status.hpp"
#include "sml_ros2_interfaces/srv/describe_state_machine.hpp"
#include "test_fsm.hpp"

namespace
{
using namespace std::chrono_literals;
using Status = sml_ros2_interfaces::msg::StateMachineStatus;
using Describe = sml_ros2_interfaces::srv::DescribeStateMachine;
using Machine = sml_ros2::Machine<test_fsm::Fsm, test_fsm::Context>;

class IntrospectionTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override { executor_.add_node(node_); }

  void spin_until(std::function<bool()> const & done)
  {
    auto const deadline = std::chrono::steady_clock::now() + 5s;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(5ms);
    }
  }

  rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("introspection_test");
  rclcpp::executors::SingleThreadedExecutor executor_;
  test_fsm::Context context_;
  Machine machine_{*node_, context_};
};

TEST_F(IntrospectionTest, PublishesTheActiveStatesWhenTheyChange)
{
  auto statuses = std::vector<Status>{};
  auto const subscription = node_->create_subscription<Status>(
    "~/state", 10, [&statuses](Status const & status) { statuses.push_back(status); });
  sml_ros2::publish_status(machine_, *node_, "~/state", 1h);
  machine_.start();
  spin_until([&statuses] { return !statuses.empty(); });

  machine_.process_event(test_fsm::Go{});
  spin_until([&statuses] { return statuses.size() >= 2; });

  ASSERT_EQ(statuses.size(), 2U);
  EXPECT_EQ(statuses[1].machine, "Fsm");
  ASSERT_EQ(statuses[1].active_states.size(), 1U);
  EXPECT_EQ(statuses[1].active_states[0].states, (std::vector<std::string>{"Moving", "Driving"}));
  EXPECT_EQ(statuses[1].last_event, "Go");
}

TEST_F(IntrospectionTest, RepublishesTheStatusEveryPeriod)
{
  auto count = 0;
  auto const subscription =
    node_->create_subscription<Status>("~/state", 10, [&count](Status const &) { ++count; });
  sml_ros2::publish_status(machine_, *node_, "~/state", 10ms);

  spin_until([&count] { return count >= 3; });

  EXPECT_GE(count, 3);
}

TEST_F(IntrospectionTest, DescribeServiceReturnsThePlantUml)
{
  sml_ros2::serve_description(machine_, *node_);
  auto const client = node_->create_client<Describe>("~/describe");
  ASSERT_TRUE(client->wait_for_service(5s));

  auto future = client->async_send_request(std::make_shared<Describe::Request>());
  executor_.spin_until_future_complete(future, 5s);

  EXPECT_EQ(future.get()->plantuml, machine_.plantuml());
}
}  // namespace

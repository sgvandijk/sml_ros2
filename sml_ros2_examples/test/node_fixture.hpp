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

#ifndef NODE_FIXTURE_HPP_
#define NODE_FIXTURE_HPP_

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sml_ros2_interfaces/msg/state_machine_status.hpp"

namespace test_support
{
// Runs a node under test next to a test node in one executor, and follows
// the node's state through its `~/state_machine/state` topic
class NodeTest : public ::testing::Test
{
protected:
  using Status = sml_ros2_interfaces::msg::StateMachineStatus;

  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override { executor_.add_node(test_node_); }

  // Adds the node under test, called `name`, once the test's fakes exist
  template <class Node>
  std::shared_ptr<Node> start(std::string const & name, rclcpp::NodeOptions const & options)
  {
    status_ = test_node_->create_subscription<Status>(
      "/" + name + "/state_machine/state", 10,
      [this](Status const & status) { last_status_ = status; });
    auto const node = std::make_shared<Node>(options);
    executor_.add_node(node);
    return node;
  }

  // Spins until the node's only region is in `state`, and returns whether it got there
  bool reaches(std::string const & state, std::chrono::seconds limit = std::chrono::seconds{10})
  {
    spin_until([this, &state] { return current_state() == state; }, limit);
    return current_state() == state;
  }

  void spin_until(
    std::function<bool()> const & done, std::chrono::seconds limit = std::chrono::seconds{10})
  {
    auto const deadline = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(std::chrono::milliseconds{5});
    }
  }

  rclcpp::Node::SharedPtr test_node_ = std::make_shared<rclcpp::Node>("test_node");

private:
  std::string current_state() const
  {
    if (last_status_.active_states.empty()) {
      return "";
    }
    return last_status_.active_states.front();
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Status>::SharedPtr status_;
  Status last_status_;
};
}  // namespace test_support

#endif  // NODE_FIXTURE_HPP_

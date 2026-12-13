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

#ifndef ROS_FIXTURE_HPP_
#define ROS_FIXTURE_HPP_

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"

namespace test_support
{
// A node in an executor that the test spins itself
class RosTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override { executor_.add_node(node_); }

  void spin_until(
    std::function<bool()> const & done, std::chrono::milliseconds limit = std::chrono::seconds{5})
  {
    auto const deadline = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(std::chrono::milliseconds{5});
    }
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    spin_until([] { return false; }, duration);
  }

  rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("test_node");
  rclcpp::executors::SingleThreadedExecutor executor_;
};
}  // namespace test_support

#endif  // ROS_FIXTURE_HPP_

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

#include <memory>
#include <optional>

#include "motor_enabler_node.hpp"
#include "node_fixture.hpp"
#include "sml_ros2/fake_servers.hpp"

// Checks the node's wiring against a fake motor driver

namespace
{
using motor_enabler::MotorEnablerNode;
using SetBool = MotorEnablerNode::SetBool;

class MotorEnablerNodeTest : public test_support::NodeTest
{
protected:
  // Short delays, so the node retries quickly after a missed first call
  void start_node()
  {
    node_ = start<MotorEnablerNode>(
      "motor_enabler",
      rclcpp::NodeOptions{}.parameter_overrides({{"retry_delay", 0.05}, {"call_timeout", 0.1}}));
  }

  std::shared_ptr<MotorEnablerNode> node_;
};

TEST_F(MotorEnablerNodeTest, AsksTheDriverToEnableTheMotorsAndBecomesReady)
{
  auto driver = sml_ros2::FakeService<SetBool>{
    *test_node_, "motor_driver/enable", SetBool::Response{}.set__success(true)};

  start_node();

  EXPECT_TRUE(reaches("Ready"));
  ASSERT_FALSE(driver.requests().empty());
  EXPECT_TRUE(driver.requests().back().data);
}

TEST_F(MotorEnablerNodeTest, KeepsAskingWhileTheDriverRefuses)
{
  auto driver = sml_ros2::FakeService<SetBool>{
    *test_node_, "motor_driver/enable", SetBool::Response{}.set__success(false)};
  start_node();
  spin_until([&driver] { return driver.requests().size() >= 2; });

  driver.respond_with(SetBool::Response{}.set__success(true));

  EXPECT_GE(driver.requests().size(), 2U);
  EXPECT_TRUE(reaches("Ready"));
}

TEST_F(MotorEnablerNodeTest, KeepsAskingWhenTheDriverDoesNotAnswer)
{
  auto driver = sml_ros2::FakeService<SetBool>{*test_node_, "motor_driver/enable"};
  driver.stop_responding();
  start_node();

  spin_until([&driver] { return driver.requests().size() >= 2; });

  EXPECT_GE(driver.requests().size(), 2U);
}
}  // namespace

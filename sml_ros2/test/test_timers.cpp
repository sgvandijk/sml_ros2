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

#include "fake_machine.hpp"
#include "rcl/timer.h"
#include "rclcpp/rclcpp.hpp"
#include "ros_fixture.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sml_ros2/detail/timers.hpp"
#include "sml_ros2/inputs.hpp"

namespace
{
using namespace std::chrono_literals;

rcl_clock_type_t clock_type(rclcpp::TimerBase & timer)
{
  rcl_clock_t * clock = nullptr;
  EXPECT_EQ(rcl_timer_clock(timer.get_timer_handle().get(), &clock), RCL_RET_OK);
  return clock->type;
}

using TimersTest = test_support::RosTest;

class SimulatedTimersTest : public test_support::RosTest
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>(
      "test_node", rclcpp::NodeOptions{}.parameter_overrides({{"use_sim_time", true}}));
    RosTest::SetUp();
  }
};

// The system clock can be corrected while a timeout runs, which would make it
// fire early or late
TEST_F(TimersTest, RunOnASteadyClockWithoutSimulatedTime)
{
  auto const timers = sml_ros2::detail::Timers{*node_, nullptr};

  EXPECT_EQ(clock_type(*timers.after(1s, [] {})), RCL_STEADY_TIME);
  EXPECT_EQ(clock_type(*timers.every(1s, [] {})), RCL_STEADY_TIME);
}

TEST_F(SimulatedTimersTest, FollowSimulatedTime)
{
  auto const timers = sml_ros2::detail::Timers{*node_, nullptr};
  auto fired = false;

  auto const timer = timers.after(10ms, [&fired] { fired = true; });
  spin_for(50ms);
  EXPECT_FALSE(fired) << "Simulated time stands still";

  auto const clock = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 1);
  auto time = rclcpp::Time{1, 0, RCL_ROS_TIME};
  auto const ticking = node_->create_wall_timer(5ms, [&] {
    time += rclcpp::Duration{10ms};
    clock->publish(rosgraph_msgs::msg::Clock{}.set__clock(time));
  });
  spin_until([&fired] { return fired; });
  EXPECT_TRUE(fired);
}

TEST_F(SimulatedTimersTest, BoundTimerFollowsSimulatedTime)
{
  auto machine = test_fakes::FakeMachine{
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)};

  sml_ros2::bind_timer(machine, *node_, 10ms);
  spin_for(50ms);

  EXPECT_TRUE(machine.events.empty()) << "Simulated time stands still";
}
}  // namespace

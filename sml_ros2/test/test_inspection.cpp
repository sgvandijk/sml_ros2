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
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "ros_fixture.hpp"
#include "sml_ros2/diagram.hpp"
#include "sml_ros2/inspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2_interfaces/msg/state_machine_diagram.hpp"
#include "sml_ros2_interfaces/msg/state_machine_status.hpp"
#include "sml_ros2_interfaces/srv/describe_state_machine.hpp"
#include "test_fsm.hpp"

namespace
{
using namespace std::chrono_literals;
using Status = sml_ros2_interfaces::msg::StateMachineStatus;
using Describe = sml_ros2_interfaces::srv::DescribeStateMachine;
using Machine = sml_ros2::Machine<test_fsm::Fsm, test_fsm::Context>;

class InspectionTest : public test_support::RosTest
{
protected:
  test_fsm::Context context_;
  Machine machine_{*node_, context_};
};

TEST_F(InspectionTest, PublishesTheActiveStatesWhenTheyChange)
{
  auto statuses = std::vector<Status>{};
  auto const subscription = node_->create_subscription<Status>(
    "~/state_machine/state", 10,
    [&statuses](Status const & status) { statuses.push_back(status); });
  sml_ros2::enable_inspection(machine_, *node_);
  machine_.start();
  spin_until([&statuses] { return !statuses.empty(); });

  machine_.process_event(test_fsm::Go{});
  spin_until([&statuses] { return statuses.size() >= 2; });

  ASSERT_EQ(statuses.size(), 2U);
  EXPECT_EQ(statuses[1].machine, "Fsm");
  EXPECT_EQ(statuses[1].active_states, (std::vector<std::string>{"Moving/Driving"}));
  EXPECT_EQ(statuses[1].last_event, "Go");
}

TEST_F(InspectionTest, ShowsTheCurrentStatesToLateJoiners)
{
  machine_.start();
  sml_ros2::enable_inspection(machine_, *node_);
  auto statuses = std::vector<Status>{};

  auto const subscription = node_->create_subscription<Status>(
    "~/state_machine/state", rclcpp::QoS{1}.transient_local(),
    [&statuses](Status const & status) { statuses.push_back(status); });
  spin_until([&statuses] { return !statuses.empty(); });

  ASSERT_EQ(statuses.size(), 1U);
  EXPECT_EQ(statuses[0].active_states, (std::vector<std::string>{"Idle"}));
}

TEST_F(InspectionTest, ShowsOneActiveStatePerRegion)
{
  auto robot = sml_ros2::Machine<test_fsm::Robot>{*node_};
  auto status = Status{};
  auto const subscription = node_->create_subscription<Status>(
    "~/state_machine/state", 10, [&status](Status const & received) { status = received; });
  sml_ros2::enable_inspection(robot, *node_);
  robot.start();

  robot.process_event(test_fsm::Go{});
  spin_until([&status] { return status.last_event == "Go"; });

  EXPECT_EQ(status.active_states, (std::vector<std::string>{"Moving/Driving", "BatteryOk"}));
}

TEST_F(InspectionTest, KeepsTheMachinesOfOneNodeApartByName)
{
  auto robot = sml_ros2::Machine<test_fsm::Robot>{*node_};
  auto fsm_status = Status{};
  auto robot_status = Status{};
  auto const fsm_subscription = node_->create_subscription<Status>(
    "~/state_machine/state", 10, [&fsm_status](Status const & received) { fsm_status = received; });
  auto const robot_subscription = node_->create_subscription<Status>(
    "~/robot/state", 10, [&robot_status](Status const & received) { robot_status = received; });
  sml_ros2::enable_inspection(machine_, *node_);
  sml_ros2::enable_inspection(robot, *node_, "robot");

  machine_.start();
  robot.start();
  spin_until([&] { return !fsm_status.machine.empty() && !robot_status.machine.empty(); });

  EXPECT_EQ(fsm_status.machine, "Fsm");
  EXPECT_EQ(robot_status.machine, "Robot");
  EXPECT_EQ(node_->count_publishers("~/robot/diagram"), 1U);
  EXPECT_EQ(node_->count_services("~/robot/describe"), 1U);
}

TEST_F(InspectionTest, PublishesHowTheActiveStatesWereEntered)
{
  auto status = Status{};
  auto const subscription = node_->create_subscription<Status>(
    "~/state_machine/state", 10, [&status](Status const & received) { status = received; });
  sml_ros2::enable_inspection(machine_, *node_);
  machine_.start();

  machine_.process_event(test_fsm::Go{});
  spin_until([&status] { return status.last_event == "Go"; });

  ASSERT_EQ(status.entries.size(), 2U);
  EXPECT_EQ(status.entries[0].state, "Moving");
  EXPECT_EQ(status.entries[0].source, "Idle");
  EXPECT_EQ(status.entries[0].event, "Go");
  EXPECT_GT(rclcpp::Time{status.entries[0].since}.nanoseconds(), 0);
}

TEST_F(InspectionTest, ShowsTheDiagramToLateJoiners)
{
  using Diagram = sml_ros2_interfaces::msg::StateMachineDiagram;
  sml_ros2::enable_inspection(machine_, *node_);
  auto diagram = Diagram{};

  auto const subscription = node_->create_subscription<Diagram>(
    "~/state_machine/diagram", rclcpp::QoS{1}.transient_local(),
    [&diagram](Diagram const & message) { diagram = message; });
  spin_until([&diagram] { return !diagram.machine.empty(); });

  EXPECT_EQ(diagram.machine, "Fsm");
  ASSERT_EQ(diagram.states.size(), 3U);
  EXPECT_EQ(diagram.states[0].path, "Idle");
  EXPECT_TRUE(diagram.states[0].initial);
  EXPECT_EQ(diagram.states[2].path, "Moving/Driving");
  ASSERT_FALSE(diagram.transitions.empty());
  EXPECT_EQ(diagram.transitions[0].source, "Idle");
  EXPECT_EQ(diagram.transitions[0].target, "Moving");
  EXPECT_EQ(diagram.transitions[0].event, "Go");
}

TEST_F(InspectionTest, DescribeServiceReturnsTheRequestedFormatOrElseMermaid)
{
  sml_ros2::enable_inspection(machine_, *node_);
  auto const client = node_->create_client<Describe>("~/state_machine/describe");
  ASSERT_TRUE(client->wait_for_service(5s));
  auto const describe = [&](std::uint8_t format) {
    auto future = client->async_send_request(
      std::make_shared<Describe::Request>(Describe::Request{}.set__format(format)));
    executor_.spin_until_future_complete(future, 5s);
    return future.get()->diagram;
  };

  EXPECT_EQ(describe(Describe::Request{}.format), sml_ros2::to_mermaid(machine_.diagram()));
  EXPECT_EQ(describe(Describe::Request::MERMAID), sml_ros2::to_mermaid(machine_.diagram()));
  EXPECT_EQ(describe(Describe::Request::PLANTUML), sml_ros2::to_plantuml(machine_.diagram()));
  EXPECT_EQ(describe(99), "");
}
}  // namespace

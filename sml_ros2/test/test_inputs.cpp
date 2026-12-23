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
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include "fake_machine.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros_fixture.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/inputs.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace
{
using namespace std::chrono_literals;
using Int32 = std_msgs::msg::Int32;
using Trigger = std_srvs::srv::Trigger;

struct Positive
{
  int value;
};
struct NonPositive
{
};

class InputsTest : public test_support::RosTest
{
protected:
  // Publishes until `done` holds, since messages sent before the subscription
  // is matched are lost
  void publish_until(Int32 const & msg, std::function<bool()> const & done)
  {
    auto const publisher = node_->create_publisher<Int32>("numbers", 10);
    auto const deadline = std::chrono::steady_clock::now() + 5s;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      publisher->publish(msg);
      executor_.spin_some(10ms);
    }
  }

  test_fakes::FakeMachine machine_{
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)};
};

TEST_F(InputsTest, SubscriptionSendsReceivedEventCarryingTheMessage)
{
  sml_ros2::bind_subscription<Int32>(machine_, *node_, "numbers", 10);

  publish_until(Int32{}.set__data(7), [this] { return !machine_.events.empty(); });

  ASSERT_FALSE(machine_.events.empty());
  auto const & event = std::any_cast<sml_ros2::Received<Int32> const &>(machine_.events.front());
  EXPECT_EQ(event.msg.data, 7);
}

TEST_F(InputsTest, SubscriptionDropsMessageWhenMapperReturnsNothing)
{
  auto mapped = 0;
  sml_ros2::bind_subscription<Int32>(
    machine_, *node_, "numbers", 10, [&mapped](Int32 const &) -> std::optional<Positive> {
      ++mapped;
      return std::nullopt;
    });

  publish_until(Int32{}.set__data(-1), [&mapped] { return mapped > 0; });

  ASSERT_GT(mapped, 0);
  EXPECT_TRUE(machine_.events.empty());
}

TEST_F(InputsTest, SubscriptionSendsTheEventAVariantHolds)
{
  sml_ros2::bind_subscription<Int32>(
    machine_, *node_, "numbers", 10, [](Int32 const & msg) -> std::variant<Positive, NonPositive> {
      if (msg.data > 0) {
        return Positive{msg.data};
      }
      return NonPositive{};
    });

  publish_until(Int32{}.set__data(3), [this] { return !machine_.events.empty(); });

  ASSERT_FALSE(machine_.events.empty());
  EXPECT_EQ(std::any_cast<Positive>(machine_.events.front()).value, 3);
}

TEST_F(InputsTest, SendsAnEventGivenInPlaceOfAMapper)
{
  sml_ros2::bind_subscription<Int32>(machine_, *node_, "numbers", 10, Positive{42});

  publish_until(Int32{}.set__data(7), [this] { return !machine_.events.empty(); });

  ASSERT_FALSE(machine_.events.empty());
  EXPECT_EQ(std::any_cast<Positive>(machine_.events.front()).value, 42);
}

TEST_F(InputsTest, ServiceRespondsWhetherTheMachineAcceptedTheEvent)
{
  struct ResetRequested
  {
  };
  sml_ros2::bind_service<Trigger>(
    machine_, *node_, "reset", [](Trigger::Request const &) { return ResetRequested{}; },
    [](bool accepted, Trigger::Response & response) { response.success = accepted; });
  auto const client = node_->create_client<Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(5s));
  auto const call = [&] {
    auto future = client->async_send_request(std::make_shared<Trigger::Request>());
    executor_.spin_until_future_complete(future, 5s);
    return future.get()->success;
  };

  machine_.accepts = false;
  auto const rejected = call();
  machine_.accepts = true;
  auto const accepted = call();

  EXPECT_FALSE(rejected);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(machine_.events.size(), 2U);
}

TEST_F(InputsTest, TimerSendsTicks)
{
  sml_ros2::bind_timer(machine_, *node_, 10ms);

  auto const deadline = std::chrono::steady_clock::now() + 5s;
  while (machine_.events.size() < 2 && std::chrono::steady_clock::now() < deadline) {
    executor_.spin_some(10ms);
  }

  ASSERT_GE(machine_.events.size(), 2U);
  EXPECT_NO_THROW(std::any_cast<sml_ros2::Tick>(machine_.events.front()));
}

// The machine relies on its mutually exclusive callback group to never
// process two events at once
TEST_F(InputsTest, EntitiesAreCreatedInTheMachinesCallbackGroup)
{
  sml_ros2::bind_subscription<Int32>(machine_, *node_, "numbers", 10);
  sml_ros2::bind_service<Trigger>(
    machine_, *node_, "reset", [](Trigger::Request const &) { return NonPositive{}; },
    [](bool, Trigger::Response &) {});
  sml_ros2::bind_timer(machine_, *node_, 1s);

  ASSERT_EQ(machine_.entities.size(), 3U);
  auto const owned = [this](std::size_t index) {
    return [entity = machine_.entities[index]](auto const & ptr) {
      return !ptr.owner_before(entity) && !entity.owner_before(ptr);
    };
  };
  auto const group = machine_.callback_group();
  EXPECT_TRUE(group->find_subscription_ptrs_if(owned(0)));
  EXPECT_TRUE(group->find_service_ptrs_if(owned(1)));
  EXPECT_TRUE(group->find_timer_ptrs_if(owned(2)));
}
}  // namespace

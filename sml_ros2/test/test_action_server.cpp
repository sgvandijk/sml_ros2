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
#include <optional>
#include <vector>

#include "example_interfaces/action/fibonacci.hpp"
#include "fake_machine.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "ros_fixture.hpp"
#include "sml_ros2/action_server.hpp"
#include "sml_ros2/events.hpp"

namespace
{
using namespace std::chrono_literals;
using Fibonacci = example_interfaces::action::Fibonacci;
using Client = rclcpp_action::Client<Fibonacci>;

Fibonacci::Result result(std::vector<int> sequence)
{
  return Fibonacci::Result{}.set__sequence(sequence);
}

// What the client saw of one goal
struct Outcome
{
  std::optional<bool> accepted;
  std::optional<rclcpp_action::ResultCode> code;
  std::vector<int> sequence;
  std::vector<std::size_t> feedback_lengths;
  // Weak, as the handle holds callbacks that hold this
  Client::GoalHandle::WeakPtr handle;
};

class ActionServerTest : public test_support::RosTest
{
protected:
  void SetUp() override
  {
    RosTest::SetUp();
    spin_until([this] { return client_->action_server_is_ready(); });
  }

  // Sends a goal and waits until the server has answered it
  std::shared_ptr<Outcome> send_goal(int order)
  {
    auto const outcome = std::make_shared<Outcome>();
    auto options = Client::SendGoalOptions{};
    options.goal_response_callback = [outcome](Client::GoalHandle::SharedPtr handle) {
      outcome->accepted = handle != nullptr;
      outcome->handle = handle;
    };
    options.feedback_callback = [outcome](
                                  Client::GoalHandle::SharedPtr,
                                  std::shared_ptr<Fibonacci::Feedback const> feedback) {
      outcome->feedback_lengths.push_back(feedback->sequence.size());
    };
    options.result_callback = [outcome](Client::GoalHandle::WrappedResult const & wrapped) {
      outcome->code = wrapped.code;
      outcome->sequence = wrapped.result->sequence;
    };
    client_->async_send_goal(Fibonacci::Goal{}.set__order(order), options);
    spin_until([outcome] { return outcome->accepted.has_value(); });
    return outcome;
  }

  test_fakes::FakeMachine machine_{
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)};
  sml_ros2::ActionServer<Fibonacci> server_{machine_, *node_, "fibonacci"};
  Client::SharedPtr client_ = rclcpp_action::create_client<Fibonacci>(node_, "fibonacci");
};

TEST_F(ActionServerTest, AcceptsAGoalWhoseEventCausesATransition)
{
  auto const outcome = send_goal(3);

  EXPECT_EQ(outcome->accepted, true);
  EXPECT_TRUE(server_.has_goal());
  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::GoalReceived<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.goal.order, 3);
}

TEST_F(ActionServerTest, RejectsAGoalWhoseEventCausesNoTransition)
{
  machine_.accepts = false;

  auto const outcome = send_goal(3);

  EXPECT_EQ(outcome->accepted, false);
  EXPECT_FALSE(server_.has_goal());
}

TEST_F(ActionServerTest, KeepsTheActiveGoalWhenTheMachineRefusesANewOne)
{
  auto const first = send_goal(3);
  machine_.accepts = false;

  auto const second = send_goal(4);
  auto const had_goal = server_.has_goal();
  server_.succeed(result({0, 1, 1}));
  spin_until([first] { return first->code.has_value(); });

  EXPECT_EQ(second->accepted, false);
  EXPECT_TRUE(had_goal);
  EXPECT_EQ(first->code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(ActionServerTest, AbortsTheActiveGoalWhenTheMachineTakesANewOne)
{
  auto const first = send_goal(3);

  auto const second = send_goal(4);
  spin_until([first] { return first->code.has_value(); });
  auto const second_ended_early = second->code.has_value();
  server_.succeed(result({0, 1, 1, 2}));
  spin_until([second] { return second->code.has_value(); });

  EXPECT_EQ(first->code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(second->accepted, true);
  EXPECT_FALSE(second_ended_early);
  EXPECT_EQ(second->code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(second->sequence, (std::vector<int>{0, 1, 1, 2}));
}

TEST_F(ActionServerTest, SucceedSendsTheResultAndFreesTheServerForTheNextGoal)
{
  auto const outcome = send_goal(3);

  server_.succeed(result({0, 1, 1}));
  spin_until([outcome] { return outcome->code.has_value(); });

  EXPECT_EQ(outcome->code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(outcome->sequence, (std::vector<int>{0, 1, 1}));
  EXPECT_FALSE(server_.has_goal());
  EXPECT_EQ(send_goal(4)->accepted, true);
}

TEST_F(ActionServerTest, AGoalEndedWhileBeingAcceptedStillGetsItsResult)
{
  machine_.react = [this](std::any const &) { server_.succeed(result({0})); };

  auto const outcome = send_goal(1);
  spin_until([outcome] { return outcome->code.has_value(); });

  EXPECT_EQ(outcome->accepted, true);
  EXPECT_EQ(outcome->code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(ActionServerTest, CanceledEndsAGoalWhoseCancelRequestTheMachineAccepted)
{
  auto const outcome = send_goal(3);
  machine_.react = [this](std::any const & event) {
    if (std::any_cast<sml_ros2::CancelRequested<Fibonacci>>(&event)) {
      server_.canceled(result({0}));
    }
  };

  client_->async_cancel_goal(outcome->handle.lock());
  spin_until([outcome] { return outcome->code.has_value(); });

  EXPECT_EQ(outcome->code, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(ActionServerTest, RejectsACancelRequestWhoseEventCausesNoTransition)
{
  auto const outcome = send_goal(3);
  machine_.accepts = false;
  auto response = std::optional<int8_t>{};

  client_->async_cancel_goal(
    outcome->handle.lock(),
    [&response](Client::CancelResponse::SharedPtr cancel) { response = cancel->return_code; });
  spin_until([&response] { return response.has_value(); });

  EXPECT_EQ(response, Client::CancelResponse::ERROR_REJECTED);
  EXPECT_TRUE(server_.has_goal());
}

TEST_F(ActionServerTest, ResettingTheMachineAbortsTheGoalAndFreesTheServer)
{
  auto const first = send_goal(3);

  machine_.reset();
  spin_until([&first] { return first->code.has_value(); });
  auto const second = send_goal(5);

  EXPECT_EQ(first->code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(second->accepted, true);
}

TEST_F(ActionServerTest, PublishesFeedbackForTheActiveGoal)
{
  auto const outcome = send_goal(3);

  server_.publish_feedback(Fibonacci::Feedback{}.set__sequence({0, 1}));
  spin_until([outcome] { return !outcome->feedback_lengths.empty(); });

  EXPECT_EQ(outcome->feedback_lengths, (std::vector<std::size_t>{2}));
}

// An entry action reports progress before the goal is handed over
TEST_F(ActionServerTest, FeedbackFromWhileAGoalIsAcceptedArrivesBeforeLaterFeedback)
{
  machine_.react = [this](std::any const &) {
    server_.publish_feedback(Fibonacci::Feedback{}.set__sequence({0}));
  };

  auto const outcome = send_goal(3);
  server_.publish_feedback(Fibonacci::Feedback{}.set__sequence({0, 1}));
  spin_until([outcome] { return outcome->feedback_lengths.size() == 2; });

  EXPECT_EQ(outcome->feedback_lengths, (std::vector<std::size_t>{1, 2}));
}

TEST_F(ActionServerTest, FeedbackForARejectedGoalDoesNotReachTheNextOne)
{
  machine_.accepts = false;
  machine_.react = [this](std::any const &) {
    server_.publish_feedback(Fibonacci::Feedback{}.set__sequence({0}));
  };
  send_goal(3);
  machine_.accepts = true;
  machine_.react = nullptr;

  auto const outcome = send_goal(3);
  server_.publish_feedback(Fibonacci::Feedback{}.set__sequence({0, 1}));
  spin_until([outcome] { return !outcome->feedback_lengths.empty(); });

  EXPECT_EQ(outcome->feedback_lengths, (std::vector<std::size_t>{2}));
}

// As when a node is stopped with Ctrl+C
TEST(ActionServerShutdown, CanBeDestroyedWithAnActiveGoal)
{
  rclcpp::init(0, nullptr);
  auto const node = std::make_shared<rclcpp::Node>("test_node");
  auto machine = test_fakes::FakeMachine{
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)};
  auto const server = sml_ros2::ActionServer<Fibonacci>{machine, *node, "fibonacci"};
  auto const client = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
  ASSERT_TRUE(client->wait_for_action_server(5s));
  auto const goal = client->async_send_goal(Fibonacci::Goal{});
  ASSERT_EQ(rclcpp::spin_until_future_complete(node, goal, 5s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(server.has_goal());

  rclcpp::shutdown();
  machine.entities.clear();

  EXPECT_FALSE(server.has_goal());
}
}  // namespace

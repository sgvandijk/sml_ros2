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
#include <string>
#include <vector>

#include "captured_warnings.hpp"
#include "example_interfaces/action/fibonacci.hpp"
#include "fake_machine.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "ros_fixture.hpp"
#include "sml_ros2/action_trigger.hpp"
#include "sml_ros2/events.hpp"

namespace
{
using namespace std::chrono_literals;
using Fibonacci = example_interfaces::action::Fibonacci;
using GoalHandle = rclcpp_action::ServerGoalHandle<Fibonacci>;

Fibonacci::Goal goal(int order) { return Fibonacci::Goal{}.set__order(order); }

std::shared_ptr<Fibonacci::Result> result(std::vector<int> sequence)
{
  return std::make_shared<Fibonacci::Result>(Fibonacci::Result{}.set__sequence(sequence));
}

sml_ros2::ActionFailureReason failure_reason(std::any const & event)
{
  return std::any_cast<sml_ros2::ActionFailed<Fibonacci> const &>(event).reason;
}

class ActionTriggerTest : public test_support::RosTest
{
protected:
  // A server that keeps accepted goals for the test to end
  void serve(bool accept = true)
  {
    server_ = rclcpp_action::create_server<Fibonacci>(
      node_, "fibonacci",
      [accept](rclcpp_action::GoalUUID const &, std::shared_ptr<Fibonacci::Goal const>) {
        return accept ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                      : rclcpp_action::GoalResponse::REJECT;
      },
      [this](std::shared_ptr<GoalHandle> const) {
        ++cancel_requests_;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GoalHandle> handle) { goals_.push_back(std::move(handle)); });
  }

  void wait_until_ready(sml_ros2::ActionTrigger<Fibonacci> const & trigger)
  {
    spin_until([&trigger] { return trigger.is_ready(); });
  }

  test_fakes::FakeMachine machine_{
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)};
  rclcpp_action::Server<Fibonacci>::SharedPtr server_;
  std::vector<std::shared_ptr<GoalHandle>> goals_;
  int cancel_requests_ = 0;
};

TEST_F(ActionTriggerTest, SendsSucceededWithTheResult)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });

  goals_[0]->succeed(result({0, 1, 1}));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ActionSucceeded<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.result.sequence, (std::vector<int>{0, 1, 1}));
}

TEST_F(ActionTriggerTest, ReportsAMissingServerFromTheExecutorNotDuringSend)
{
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};

  trigger.send(goal(3));
  auto const events_during_send = machine_.events.size();
  spin_until([this] { return !machine_.events.empty(); });

  EXPECT_EQ(events_during_send, 0U);
  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ActionFailed<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.reason, sml_ros2::ActionFailureReason::Unavailable);
}

TEST_F(ActionTriggerTest, LogsFailures)
{
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  auto const warnings = test_support::CapturedWarnings{};

  trigger.send(goal(3));
  spin_until([this] { return !machine_.events.empty(); });

  EXPECT_EQ(warnings.get(), (std::vector<std::string>{"Action fibonacci unavailable"}));
}

TEST_F(ActionTriggerTest, ReportsARejectedGoal)
{
  serve(false);
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);

  trigger.send(goal(3));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ActionFailed<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.reason, sml_ros2::ActionFailureReason::Rejected);
}

TEST_F(ActionTriggerTest, CanSendAnotherGoalAsSoonAsOneIsRejected)
{
  serve(false);
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  machine_.react = [this, &trigger](std::any const &) {
    if (machine_.events.size() == 1) {
      trigger.send(goal(4));
    }
  };

  trigger.send(goal(3));
  spin_until([this] { return machine_.events.size() == 2; });

  EXPECT_EQ(machine_.events.size(), 2U);
}

TEST_F(ActionTriggerTest, ReportsAnAbortedGoalWithItsResult)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });

  goals_[0]->abort(result({0, 1}));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ActionFailed<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.reason, sml_ros2::ActionFailureReason::Aborted);
  ASSERT_TRUE(event.result.has_value());
  EXPECT_EQ(event.result->sequence, (std::vector<int>{0, 1}));
}

TEST_F(ActionTriggerTest, ReportsAGoalCanceledBySomeoneElse)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  auto const other_client = rclcpp_action::create_client<Fibonacci>(node_, "fibonacci");
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });

  other_client->async_cancel_all_goals();
  spin_until([this] { return goals_[0]->is_canceling(); });
  goals_[0]->canceled(result({}));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ActionFailed<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.reason, sml_ros2::ActionFailureReason::Canceled);
}

TEST_F(ActionTriggerTest, ReportsAServerThatDisappearsMidGoalAsUnavailable)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });

  goals_.clear();
  server_.reset();
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ActionFailed<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.reason, sml_ros2::ActionFailureReason::Unavailable);
}

TEST_F(ActionTriggerTest, SendsGoalsAgainOnceALostServerIsBack)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });
  goals_.clear();
  server_.reset();
  spin_until([this] { return !machine_.events.empty(); });
  machine_.events.clear();

  serve();
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });
  goals_[0]->succeed(result({0, 1, 1}));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  EXPECT_NO_THROW(
    std::any_cast<sml_ros2::ActionSucceeded<Fibonacci> const &>(machine_.events.front()));
}

TEST_F(ActionTriggerTest, KeepsALongGoalWhileItsServerIsThere)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });

  spin_for(3500ms);
  auto const events_while_running = machine_.events.size();
  goals_[0]->succeed(result({0, 1, 1}));
  spin_until([this] { return !machine_.events.empty(); });

  EXPECT_EQ(events_while_running, 0U);
  ASSERT_EQ(machine_.events.size(), 1U);
  EXPECT_NO_THROW(
    std::any_cast<sml_ros2::ActionSucceeded<Fibonacci> const &>(machine_.events.front()));
}

TEST_F(ActionTriggerTest, TimesOutAndCancelsTheGoalAfterTheDeadline)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);

  trigger.send(goal(3), 50ms);
  spin_until([this] { return !machine_.events.empty() && cancel_requests_ > 0; });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ActionFailed<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.reason, sml_ros2::ActionFailureReason::TimedOut);
  EXPECT_EQ(cancel_requests_, 1);
}

TEST_F(ActionTriggerTest, ANewGoalCancelsTheEarlierOneAndDropsItsResult)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  trigger.send(goal(2));
  spin_until([this] { return goals_.size() == 1; });

  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 2 && cancel_requests_ == 1; });
  goals_[0]->canceled(result({0}));
  goals_[1]->succeed(result({0, 1, 1}));
  spin_until([this] { return !machine_.events.empty(); });
  spin_for(50ms);

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ActionSucceeded<Fibonacci> const &>(machine_.events.front());
  EXPECT_EQ(event.result.sequence, (std::vector<int>{0, 1, 1}));
}

TEST_F(ActionTriggerTest, CancelCancelsTheGoalWithoutAnEvent)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });

  trigger.cancel();
  spin_until([this] { return cancel_requests_ == 1; });
  goals_[0]->canceled(result({}));
  spin_for(100ms);

  EXPECT_EQ(cancel_requests_, 1);
  EXPECT_TRUE(machine_.events.empty());
}

TEST_F(ActionTriggerTest, WaitsForAServerThatAppearsWithinTheServerTimeout)
{
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  trigger.set_server_timeout(5s);
  trigger.send(goal(3));
  spin_for(50ms);

  serve();
  spin_until([this] { return goals_.size() == 1; });

  ASSERT_EQ(goals_.size(), 1U);
  EXPECT_EQ(goals_[0]->get_goal()->order, 3);
  EXPECT_TRUE(machine_.events.empty());
}

TEST_F(ActionTriggerTest, ReportsAServerThatDoesNotAppearInTimeAsUnavailable)
{
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};

  trigger.set_server_timeout(50ms);
  trigger.send(goal(3));
  spin_until([this] { return machine_.events.size() == 1; });
  trigger.set_server_timeout(1h);
  trigger.send(goal(3), 50ms);
  spin_until([this] { return machine_.events.size() == 2; });

  ASSERT_EQ(machine_.events.size(), 2U);
  for (auto const & event : machine_.events) {
    EXPECT_EQ(failure_reason(event), sml_ros2::ActionFailureReason::Unavailable);
  }
}

TEST_F(ActionTriggerTest, RequestedCancelIsReportedOnceTheGoalHasEnded)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });
  spin_for(50ms);

  trigger.request_cancel();
  spin_until([this] { return goals_[0]->is_canceling(); });
  auto const events_while_canceling = machine_.events.size();
  goals_[0]->canceled(result({0}));
  spin_until([this] { return !machine_.events.empty(); });

  EXPECT_EQ(events_while_canceling, 0U);
  ASSERT_EQ(machine_.events.size(), 1U);
  EXPECT_EQ(failure_reason(machine_.events[0]), sml_ros2::ActionFailureReason::Canceled);
}

TEST_F(ActionTriggerTest, RequestedCancelReachesAGoalThatIsNotAcceptedYet)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);

  trigger.send(goal(3));
  trigger.request_cancel();
  spin_until([this] { return cancel_requests_ == 1; });
  ASSERT_EQ(goals_.size(), 1U);
  spin_until([this] { return goals_[0]->is_canceling(); });
  goals_[0]->canceled(result({}));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  EXPECT_EQ(failure_reason(machine_.events[0]), sml_ros2::ActionFailureReason::Canceled);
}

TEST_F(ActionTriggerTest, RequestedCancelEndsTheWaitForAServer)
{
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  trigger.set_server_timeout(1h);
  trigger.send(goal(3));

  trigger.request_cancel();
  auto const events_during_request = machine_.events.size();
  spin_until([this] { return !machine_.events.empty(); });

  EXPECT_EQ(events_during_request, 0U);
  ASSERT_EQ(machine_.events.size(), 1U);
  EXPECT_EQ(failure_reason(machine_.events[0]), sml_ros2::ActionFailureReason::Canceled);
}

TEST_F(ActionTriggerTest, AGoalThatSucceedsDespiteARequestedCancelIsReportedAsSucceeded)
{
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{machine_, *node_, "fibonacci"};
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });
  spin_for(50ms);

  trigger.request_cancel();
  spin_until([this] { return goals_[0]->is_canceling(); });
  goals_[0]->succeed(result({0, 1, 1}));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  EXPECT_NE(std::any_cast<sml_ros2::ActionSucceeded<Fibonacci>>(&machine_.events.front()), nullptr);
}

TEST_F(ActionTriggerTest, SendsWhatTheBuilderMapsOutcomesAndFeedbackTo)
{
  struct Progress
  {
    std::size_t length;
  };
  struct Done
  {
  };
  serve();
  auto trigger = sml_ros2::ActionTrigger<Fibonacci>{
    machine_, *node_, "fibonacci",
    sml_ros2::ActionEvents<Fibonacci>{}
      .on_succeeded([](auto const &) { return Done{}; })
      .on_feedback([](Fibonacci::Feedback const & f) { return Progress{f.sequence.size()}; })};
  wait_until_ready(trigger);
  trigger.send(goal(3));
  spin_until([this] { return goals_.size() == 1; });
  // The client drops feedback for a goal whose acceptance it has not processed
  // yet
  spin_for(50ms);

  goals_[0]->publish_feedback(
    std::make_shared<Fibonacci::Feedback>(Fibonacci::Feedback{}.set__sequence({0, 1})));
  spin_until([this] { return !machine_.events.empty(); });
  goals_[0]->succeed(result({0, 1, 1}));
  spin_until([this] { return machine_.events.size() == 2; });

  ASSERT_EQ(machine_.events.size(), 2U);
  EXPECT_EQ(std::any_cast<Progress>(machine_.events[0]).length, 2U);
  EXPECT_NO_THROW(std::any_cast<Done>(machine_.events[1]));
}
TEST(ActionFailureReason, NamesEveryReason)
{
  using sml_ros2::ActionFailureReason;

  EXPECT_STREQ(sml_ros2::to_string(ActionFailureReason::Unavailable), "unavailable");
  EXPECT_STREQ(sml_ros2::to_string(ActionFailureReason::Rejected), "rejected");
  EXPECT_STREQ(sml_ros2::to_string(ActionFailureReason::Aborted), "aborted");
  EXPECT_STREQ(sml_ros2::to_string(ActionFailureReason::Canceled), "canceled");
  EXPECT_STREQ(sml_ros2::to_string(ActionFailureReason::TimedOut), "timed out");
}
}  // namespace

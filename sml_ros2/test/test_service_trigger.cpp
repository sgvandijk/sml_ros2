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
#include <utility>
#include <vector>

#include "captured_warnings.hpp"
#include "fake_machine.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros_fixture.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/service_trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace
{
using namespace std::chrono_literals;
using SetBool = std_srvs::srv::SetBool;

SetBool::Request request(bool data) { return SetBool::Request{}.set__data(data); }

class ServiceTriggerTest : public test_support::RosTest
{
protected:
  // A server that answers at once, echoing the request in the message
  void serve_immediately()
  {
    server_ = node_->create_service<SetBool>(
      "power", [](
                 std::shared_ptr<SetBool::Request> const request,
                 std::shared_ptr<SetBool::Response> response) {
        response->success = true;
        response->message = request->data ? "on" : "off";
      });
  }

  // A server that answers only when the test calls respond()
  void serve_on_demand()
  {
    server_ = node_->create_service<SetBool>(
      "power", [this](
                 std::shared_ptr<rmw_request_id_t> const header,
                 std::shared_ptr<SetBool::Request> const request) {
        pending_.emplace_back(*header, *request);
      });
  }

  void respond(std::size_t index)
  {
    auto & [header, request] = pending_.at(index);
    auto response = SetBool::Response{};
    response.message = request.data ? "on" : "off";
    server_->send_response(header, response);
  }

  test_fakes::FakeMachine machine_{
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)};
  rclcpp::Service<SetBool>::SharedPtr server_;
  std::vector<std::pair<rmw_request_id_t, SetBool::Request>> pending_;
};

TEST_F(ServiceTriggerTest, SendsTheResponseAsAnEvent)
{
  serve_immediately();
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  spin_until([&trigger] { return trigger.is_ready(); });

  trigger.call(request(true));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ServiceResponse<SetBool> const &>(machine_.events.front());
  EXPECT_EQ(event.response.message, "on");
}

struct PoweredOn
{
};

auto powered_on_events()
{
  return sml_ros2::ServiceEvents<SetBool>{}.on_response([](auto const &) { return PoweredOn{}; });
}

TEST_F(ServiceTriggerTest, SendsWhatTheResponseMapperReturns)
{
  serve_immediately();
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power", powered_on_events()};
  spin_until([&trigger] { return trigger.is_ready(); });

  trigger.call(request(true));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  EXPECT_NO_THROW(std::any_cast<PoweredOn>(machine_.events.front()));
}

TEST_F(ServiceTriggerTest, KeepsTheDefaultFailureEventsWhenOnlyTheResponseIsMapped)
{
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power", powered_on_events()};

  trigger.call(request(true));
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ServiceFailed<SetBool> const &>(machine_.events.front());
  EXPECT_EQ(event.reason, sml_ros2::ServiceFailureReason::Unavailable);
}

TEST_F(ServiceTriggerTest, ReportsAMissingServerFromTheExecutorNotDuringTheCall)
{
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};

  trigger.call(request(true));
  auto const events_during_call = machine_.events.size();
  spin_until([this] { return !machine_.events.empty(); });

  EXPECT_EQ(events_during_call, 0U);
  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ServiceFailed<SetBool> const &>(machine_.events.front());
  EXPECT_EQ(event.reason, sml_ros2::ServiceFailureReason::Unavailable);
}

TEST_F(ServiceTriggerTest, WaitsForAServerThatAppearsWithinTheServerTimeout)
{
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  trigger.set_server_timeout(5s);
  trigger.call(request(true));
  spin_for(50ms);

  serve_immediately();
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ServiceResponse<SetBool> const &>(machine_.events.front());
  EXPECT_EQ(event.response.message, "on");
}

TEST_F(ServiceTriggerTest, ReportsAServerThatDoesNotAppearInTimeAsUnavailable)
{
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};

  trigger.set_server_timeout(50ms);
  trigger.call(request(true));
  spin_until([this] { return machine_.events.size() == 1; });
  trigger.set_server_timeout(1h);
  trigger.call(request(true), 50ms);
  spin_until([this] { return machine_.events.size() == 2; });

  ASSERT_EQ(machine_.events.size(), 2U);
  for (auto const & event : machine_.events) {
    EXPECT_EQ(
      std::any_cast<sml_ros2::ServiceFailed<SetBool> const &>(event).reason,
      sml_ros2::ServiceFailureReason::Unavailable);
  }
}

TEST_F(ServiceTriggerTest, CancelEndsTheWaitForAServer)
{
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  trigger.set_server_timeout(5s);
  trigger.call(request(true));

  trigger.cancel();
  serve_on_demand();
  spin_until([&trigger] { return trigger.is_ready(); });
  spin_for(200ms);

  EXPECT_TRUE(pending_.empty());
  EXPECT_TRUE(machine_.events.empty());
}

TEST_F(ServiceTriggerTest, ReportsATimeoutWhenNoResponseArrivesInTime)
{
  serve_on_demand();
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  spin_until([&trigger] { return trigger.is_ready(); });

  trigger.call(request(true), 50ms);
  spin_until([this] { return !machine_.events.empty(); });

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ServiceFailed<SetBool> const &>(machine_.events.front());
  EXPECT_EQ(event.reason, sml_ros2::ServiceFailureReason::TimedOut);
}

TEST_F(ServiceTriggerTest, DropsTheResponseOfAReplacedCall)
{
  serve_on_demand();
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  spin_until([&trigger] { return trigger.is_ready(); });
  trigger.call(request(false));
  spin_until([this] { return pending_.size() == 1; });

  trigger.call(request(true));
  spin_until([this] { return pending_.size() == 2; });
  respond(0);
  respond(1);
  spin_for(100ms);

  ASSERT_EQ(machine_.events.size(), 1U);
  auto const & event =
    std::any_cast<sml_ros2::ServiceResponse<SetBool> const &>(machine_.events.front());
  EXPECT_EQ(event.response.message, "on");
}

TEST_F(ServiceTriggerTest, CancelDropsTheResponseWithoutAnEvent)
{
  serve_on_demand();
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  spin_until([&trigger] { return trigger.is_ready(); });
  trigger.call(request(true), 50ms);
  spin_until([this] { return pending_.size() == 1; });

  trigger.cancel();
  respond(0);
  spin_for(100ms);

  EXPECT_TRUE(machine_.events.empty());
}

TEST_F(ServiceTriggerTest, LogsFailures)
{
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  auto const warnings = test_support::CapturedWarnings{};

  trigger.call(request(true));
  spin_until([this] { return !machine_.events.empty(); });

  EXPECT_EQ(warnings.get(), (std::vector<std::string>{"Service power unavailable"}));
}

TEST_F(ServiceTriggerTest, DoesNothingOnceTheMachineIsGone)
{
  auto trigger = sml_ros2::ServiceTrigger<SetBool>{machine_, *node_, "power"};
  machine_.entities.clear();

  trigger.call(request(true));
  spin_for(50ms);

  EXPECT_TRUE(machine_.events.empty());
}
TEST(ServiceFailureReason, NamesEveryReason)
{
  using sml_ros2::ServiceFailureReason;

  EXPECT_STREQ(sml_ros2::to_string(ServiceFailureReason::Unavailable), "unavailable");
  EXPECT_STREQ(sml_ros2::to_string(ServiceFailureReason::TimedOut), "timed out");
}
}  // namespace

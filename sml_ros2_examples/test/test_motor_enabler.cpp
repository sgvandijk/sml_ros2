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

#include "boost/sml.hpp"
#include "sml_ros2_examples/motor_enabler.hpp"

namespace
{
using boost::sml::state;
using motor_enabler::EnableFailed;
using motor_enabler::Enabling;
using motor_enabler::Failed;
using motor_enabler::MotorsEnabled;
using motor_enabler::Ready;
using motor_enabler::Retry;

class FakePorts : public motor_enabler::Ports
{
public:
  void request_enable() override { ++requests; }

  int requests = 0;
};

class MotorEnablerTest : public ::testing::Test
{
protected:
  FakePorts ports_;
  boost::sml::sm<motor_enabler::MotorEnabler> sm_{static_cast<motor_enabler::Ports &>(ports_)};
};

TEST_F(MotorEnablerTest, RequestsEnableOnStartup)
{
  EXPECT_TRUE(sm_.is(state<Enabling>));
  EXPECT_EQ(ports_.requests, 1);
}

TEST_F(MotorEnablerTest, IsReadyOnceTheMotorsAreEnabled)
{
  sm_.process_event(MotorsEnabled{});

  EXPECT_TRUE(sm_.is(state<Ready>));
}

TEST_F(MotorEnablerTest, RequestsAgainOnRetryAfterAFailure)
{
  sm_.process_event(EnableFailed{});
  auto const requests_after_failure = ports_.requests;

  sm_.process_event(Retry{});

  EXPECT_EQ(requests_after_failure, 1);
  EXPECT_TRUE(sm_.is(state<Enabling>));
  EXPECT_EQ(ports_.requests, 2);
}

TEST_F(MotorEnablerTest, IgnoresALateFailureOnceReady)
{
  sm_.process_event(MotorsEnabled{});

  auto const handled = sm_.process_event(EnableFailed{});

  EXPECT_FALSE(handled);
  EXPECT_TRUE(sm_.is(state<Ready>));
}
}  // namespace

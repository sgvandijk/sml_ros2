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

#include <vector>

#include "boost/sml.hpp"
#include "sml_ros2_examples/drive_mode.hpp"

namespace
{
using boost::sml::state;
using drive_mode::Autonomous;
using drive_mode::Disengage;
using drive_mode::Engage;
using drive_mode::Manual;
using drive_mode::Pause;
using drive_mode::Paused;
using drive_mode::Resume;

class FakePorts : public drive_mode::Ports
{
public:
  void enable_autonomy(bool enabled) override { autonomy.push_back(enabled); }

  std::vector<bool> autonomy;
};

class DriveModeTest : public ::testing::Test
{
protected:
  FakePorts ports_;
  boost::sml::sm<drive_mode::DriveMode> sm_{static_cast<drive_mode::Ports &>(ports_)};
};

TEST_F(DriveModeTest, StartsInManualWithAutonomyDisabled)
{
  EXPECT_TRUE(sm_.is(state<Manual>));
  EXPECT_EQ(ports_.autonomy, (std::vector<bool>{false}));
}

TEST_F(DriveModeTest, EngagingEnablesAutonomy)
{
  sm_.process_event(Engage{});

  EXPECT_TRUE(sm_.is(state<Autonomous>));
  EXPECT_TRUE(ports_.autonomy.back());
}

TEST_F(DriveModeTest, PausingDisablesAutonomyUntilResumed)
{
  sm_.process_event(Engage{});

  sm_.process_event(Pause{});
  auto const while_paused = ports_.autonomy.back();
  sm_.process_event(Resume{});

  EXPECT_FALSE(while_paused);
  EXPECT_TRUE(sm_.is(state<Autonomous>));
  EXPECT_TRUE(ports_.autonomy.back());
}

TEST_F(DriveModeTest, DisengagingFromPausedReturnsToManual)
{
  sm_.process_event(Engage{});
  sm_.process_event(Pause{});

  sm_.process_event(Disengage{});

  EXPECT_TRUE(sm_.is(state<Manual>));
  EXPECT_FALSE(ports_.autonomy.back());
}

TEST_F(DriveModeTest, RejectsResumeInManual)
{
  auto const handled = sm_.process_event(Resume{});

  EXPECT_FALSE(handled);
  EXPECT_TRUE(sm_.is(state<Manual>));
}
}  // namespace

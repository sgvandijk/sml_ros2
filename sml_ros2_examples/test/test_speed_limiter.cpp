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

#include <limits>
#include <variant>
#include <vector>

#include "boost/sml.hpp"
#include "sml_ros2_examples/speed_limiter.hpp"

// The machine is tested without ROS: a plain SML state machine, with a fake
// for the ports.

namespace
{
using speed_limiter::Clear;
using speed_limiter::ObstacleClose;
using speed_limiter::ObstacleNear;
using speed_limiter::PathClear;
using speed_limiter::Slow;
using speed_limiter::Stopped;

class FakePorts : public speed_limiter::Ports
{
public:
  void limit_speed(double max_speed) override { limits.push_back(max_speed); }

  std::vector<double> limits;
};

class SpeedLimiterTest : public ::testing::Test
{
protected:
  FakePorts ports_;
  speed_limiter::Context context_{2.0, 0.5, 1.5, 0.3};
  boost::sml::sm<speed_limiter::SpeedLimiter> sm_{
    static_cast<speed_limiter::Ports &>(ports_), context_};
};

TEST_F(SpeedLimiterTest, StartsAtCruiseSpeed)
{
  EXPECT_TRUE(sm_.is(boost::sml::state<Clear>));
  EXPECT_EQ(ports_.limits, (std::vector<double>{1.5}));
}

TEST_F(SpeedLimiterTest, SlowsDownWhenAnObstacleIsNear)
{
  sm_.process_event(ObstacleNear{});

  EXPECT_TRUE(sm_.is(boost::sml::state<Slow>));
  EXPECT_EQ(ports_.limits.back(), 0.3);
}

TEST_F(SpeedLimiterTest, StopsWhenAnObstacleIsClose)
{
  sm_.process_event(ObstacleNear{});

  sm_.process_event(ObstacleClose{});

  EXPECT_TRUE(sm_.is(boost::sml::state<Stopped>));
  EXPECT_EQ(ports_.limits.back(), 0.0);
}

TEST_F(SpeedLimiterTest, ResumesCruisingOnceThePathIsClear)
{
  sm_.process_event(ObstacleClose{});

  sm_.process_event(PathClear{});

  EXPECT_TRUE(sm_.is(boost::sml::state<Clear>));
  EXPECT_EQ(ports_.limits.back(), 1.5);
}

TEST_F(SpeedLimiterTest, RepeatedReadingsInTheSameZoneDoNotRepublish)
{
  sm_.process_event(ObstacleNear{});

  sm_.process_event(ObstacleNear{});

  EXPECT_EQ(ports_.limits, (std::vector<double>{1.5, 0.3}));
}

TEST(Classify, MapsRangesToZones)
{
  auto const context = speed_limiter::Context{2.0, 0.5, 1.5, 0.3};

  EXPECT_TRUE(std::holds_alternative<PathClear>(speed_limiter::classify(3.0, context)));
  EXPECT_TRUE(std::holds_alternative<ObstacleNear>(speed_limiter::classify(1.0, context)));
  EXPECT_TRUE(std::holds_alternative<ObstacleClose>(speed_limiter::classify(0.2, context)));
}

TEST(Classify, TreatsNothingInRangeAsClear)
{
  auto const context = speed_limiter::Context{2.0, 0.5, 1.5, 0.3};

  auto const zone = speed_limiter::classify(std::numeric_limits<double>::infinity(), context);

  EXPECT_TRUE(std::holds_alternative<PathClear>(zone));
}

TEST(Classify, TreatsAnInvalidReadingAsAnObstacleClose)
{
  auto const context = speed_limiter::Context{2.0, 0.5, 1.5, 0.3};

  auto const zone = speed_limiter::classify(std::numeric_limits<double>::quiet_NaN(), context);

  EXPECT_TRUE(std::holds_alternative<ObstacleClose>(zone));
}
}  // namespace

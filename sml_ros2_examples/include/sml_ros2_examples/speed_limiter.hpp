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

#ifndef SML_ROS2_EXAMPLES__SPEED_LIMITER_HPP_
#define SML_ROS2_EXAMPLES__SPEED_LIMITER_HPP_

#include <variant>

#include "boost/sml.hpp"

// Limits a robot's speed by how close the nearest obstacle ahead is. The
// machine knows nothing about ROS: it reacts to events and acts through Outputs,
// so it can be tested on its own.

namespace speed_limiter
{
// Events
struct PathClear
{
};
struct ObstacleNear
{
};
struct ObstacleClose
{
};

// States
struct Clear
{
};
struct Slow
{
};
struct Stopped
{
};

// Everything the machine does to the outside world
class Outputs
{
public:
  virtual ~Outputs() = default;
  virtual void limit_speed(double max_speed) = 0;
};

struct Context
{
  double near_distance;   // m
  double close_distance;  // m
  double cruise_speed;    // m/s
  double slow_speed;      // m/s
};

// Mapping from received observations to events
inline std::variant<PathClear, ObstacleNear, ObstacleClose> classify(
  double range, Context const & ctx)
{
  // An invalid reading, such as NaN, counts as an obstacle close by:
  // the robot stops rather than drive on without knowing what is
  // ahead.
  if (!(range >= ctx.close_distance)) {
    return ObstacleClose{};
  }
  if (range < ctx.near_distance) {
    return ObstacleNear{};
  }
  return PathClear{};
}

// Actions
struct LimitToCruiseSpeed
{
  void operator()(Outputs & outputs, Context const & ctx) const
  {
    outputs.limit_speed(ctx.cruise_speed);
  }
};
struct LimitToSlowSpeed
{
  void operator()(Outputs & outputs, Context const & ctx) const
  {
    outputs.limit_speed(ctx.slow_speed);
  }
};
struct Stop
{
  void operator()(Outputs & outputs) const { outputs.limit_speed(0.0); }
};

struct SpeedLimiter
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::on_entry;
    using boost::sml::state;

    // clang-format off
    return boost::sml::make_transition_table(
      *state<Clear> + on_entry<boost::sml::_> / LimitToCruiseSpeed{},
      state<Clear> + event<ObstacleNear> = state<Slow>,
      state<Clear> + event<ObstacleClose> = state<Stopped>,

      state<Slow> + on_entry<boost::sml::_> / LimitToSlowSpeed{},
      state<Slow> + event<PathClear> = state<Clear>,
      state<Slow> + event<ObstacleClose> = state<Stopped>,

      state<Stopped> + on_entry<boost::sml::_> / Stop{},
      state<Stopped> + event<ObstacleNear> = state<Slow>,
      state<Stopped> + event<PathClear> = state<Clear>
    );
    // clang-format on
  }
};
}  // namespace speed_limiter

#endif  // SML_ROS2_EXAMPLES__SPEED_LIMITER_HPP_

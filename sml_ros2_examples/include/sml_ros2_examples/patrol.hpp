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

#ifndef SML_ROS2_EXAMPLES__PATROL_HPP_
#define SML_ROS2_EXAMPLES__PATROL_HPP_

#include <cstddef>

#include "boost/sml.hpp"

// Drives a route of waypoints on request. When the battery runs low on the
// way, the robot drives to its charger, charges until full, and then carries
// on to the waypoint it was heading for.

namespace patrol
{
// Events
struct PatrolRequested
{
  std::size_t waypoints;
};
struct PatrolCanceled
{
};
struct NavigationSucceeded
{
};
struct NavigationFailed
{
};
struct BatteryReading
{
  double charge;  // fraction of a full charge
};
struct ChargerFailed
{
};
struct ChargingTimedOut
{
};

// States
struct Idle
{
};
struct Driving
{
};
struct ToCharger
{
};
struct Charging
{
};

enum class Failure
{
  Navigation,
  Charging
};

// Everything the machine does to the outside world
class Ports
{
public:
  virtual ~Ports() = default;
  // The outcome of each comes back later as NavigationSucceeded or
  // NavigationFailed
  virtual void navigate_to_waypoint(std::size_t index) = 0;
  virtual void navigate_to_charger() = 0;
  virtual void stop_navigating() = 0;
  // A charger that fails to start comes back later as ChargerFailed
  virtual void enable_charger() = 0;
  // Each ends the patrol request
  virtual void report_done() = 0;
  virtual void report_canceled() = 0;
  virtual void report_failed(Failure failure) = 0;
};

// The route of the current patrol
struct Route
{
  std::size_t length = 0;
  std::size_t current = 0;  // the waypoint the robot is heading for
};

// Fractions of a full charge
struct Levels
{
  double low;
  double full;
};

// Guards
struct MoreWaypoints
{
  bool operator()(Route const & route) const { return route.current + 1 < route.length; }
};
struct IsLow
{
  bool operator()(BatteryReading const & reading, Levels const & levels) const
  {
    return reading.charge < levels.low;
  }
};
struct IsFull
{
  bool operator()(BatteryReading const & reading, Levels const & levels) const
  {
    return reading.charge >= levels.full;
  }
};

// Actions
struct StartRoute
{
  void operator()(PatrolRequested const & request, Route & route, Ports & ports) const
  {
    route = Route{request.waypoints, 0};
    ports.navigate_to_waypoint(route.current);
  }
};
struct NextWaypoint
{
  void operator()(Route & route, Ports & ports) const
  {
    ++route.current;
    ports.navigate_to_waypoint(route.current);
  }
};
struct ResumeRoute
{
  void operator()(Route const & route, Ports & ports) const
  {
    ports.navigate_to_waypoint(route.current);
  }
};
struct GoToCharger
{
  void operator()(Ports & ports) const { ports.navigate_to_charger(); }
};
struct EnableCharger
{
  void operator()(Ports & ports) const { ports.enable_charger(); }
};
struct StopNavigating
{
  void operator()(Ports & ports) const { ports.stop_navigating(); }
};
struct ReportDone
{
  void operator()(Ports & ports) const { ports.report_done(); }
};
struct ReportCanceled
{
  void operator()(Ports & ports) const { ports.report_canceled(); }
};
struct ReportFailed
{
  Failure failure;
  void operator()(Ports & ports) const { ports.report_failed(failure); }
};

// The states of an active patrol. Events this table does not handle go on to
// the Patrol table, such as reaching the last waypoint.
struct OnPatrol
{
  auto operator()() const
  {
    // Also brings in the operators that combine guards and actions
    using namespace boost::sml;  // NOLINT(build/namespaces)

    // clang-format off
    return make_transition_table(
      *state<Driving> + event<NavigationSucceeded> [MoreWaypoints{}] / NextWaypoint{},
      state<Driving> + event<BatteryReading> [IsLow{}] / GoToCharger{} = state<ToCharger>,

      state<ToCharger> + event<NavigationSucceeded> / EnableCharger{} = state<Charging>,

      state<Charging> + event<BatteryReading> [IsFull{}] / ResumeRoute{} = state<Driving>
    );
    // clang-format on
  }
};

struct Patrol
{
  auto operator()() const
  {
    using namespace boost::sml;  // NOLINT(build/namespaces)

    // clang-format off
    return make_transition_table(
      *state<Idle> + event<PatrolRequested> / StartRoute{} = state<OnPatrol>,

      state<OnPatrol> + event<NavigationSucceeded> [!MoreWaypoints{}] / ReportDone{} = state<Idle>,
      state<OnPatrol> + event<PatrolCanceled> / (StopNavigating{}, ReportCanceled{}) = state<Idle>,
      state<OnPatrol> + event<NavigationFailed> / ReportFailed{Failure::Navigation} = state<Idle>,
      state<OnPatrol> + event<ChargerFailed> / ReportFailed{Failure::Charging} = state<Idle>,
      state<OnPatrol> + event<ChargingTimedOut> / ReportFailed{Failure::Charging} = state<Idle>
    );
    // clang-format on
  }
};
}  // namespace patrol

#endif  // SML_ROS2_EXAMPLES__PATROL_HPP_

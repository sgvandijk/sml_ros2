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

#ifndef SML_ROS2_EXAMPLES__DOCKING_HPP_
#define SML_ROS2_EXAMPLES__DOCKING_HPP_

#include "boost/sml.hpp"

// Docks a robot onto its charger on request. Docking succeeds once the
// charging contacts close, and fails if that takes too long. A request while
// already docked succeeds at once.

namespace docking
{
// Events
struct DockRequested
{
};
struct CancelDocking
{
};
struct ChargingStarted
{
};
struct ChargingStopped
{
};
struct DockingTimedOut
{
};

// States
struct Undocked
{
};
struct Docking
{
};
struct Docked
{
};

// Everything the machine does to the outside world
class Outputs
{
public:
  virtual ~Outputs() = default;
  // Runs or stops the controller that drives the robot onto the dock
  virtual void approach_dock(bool active) = 0;
  // Each ends the docking request
  virtual void report_docked() = 0;
  virtual void report_timed_out() = 0;
  virtual void report_canceled() = 0;
};

// Actions
struct StartApproach
{
  void operator()(Outputs & outputs) const { outputs.approach_dock(true); }
};
struct StopApproach
{
  void operator()(Outputs & outputs) const { outputs.approach_dock(false); }
};
struct ReportDocked
{
  void operator()(Outputs & outputs) const { outputs.report_docked(); }
};
struct ReportTimedOut
{
  void operator()(Outputs & outputs) const { outputs.report_timed_out(); }
};
struct ReportCanceled
{
  void operator()(Outputs & outputs) const { outputs.report_canceled(); }
};

struct Dock
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::on_entry;
    using boost::sml::on_exit;
    using boost::sml::state;

    // clang-format off
    return boost::sml::make_transition_table(
      *state<Undocked> + event<DockRequested> = state<Docking>,
      state<Undocked> + event<ChargingStarted> = state<Docked>,

      state<Docking> + on_entry<boost::sml::_> / StartApproach{},
      state<Docking> + on_exit<boost::sml::_> / StopApproach{},
      state<Docking> + event<ChargingStarted> / ReportDocked{} = state<Docked>,
      state<Docking> + event<DockingTimedOut> / ReportTimedOut{} = state<Undocked>,
      state<Docking> + event<CancelDocking> / ReportCanceled{} = state<Undocked>,

      state<Docked> + event<DockRequested> / ReportDocked{},
      state<Docked> + event<ChargingStopped> = state<Undocked>
    );
    // clang-format on
  }
};
}  // namespace docking

#endif  // SML_ROS2_EXAMPLES__DOCKING_HPP_

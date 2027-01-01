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

#ifndef SML_ROS2_EXAMPLES__DRIVE_MODE_HPP_
#define SML_ROS2_EXAMPLES__DRIVE_MODE_HPP_

#include "boost/sml.hpp"

// Decides whether the robot's autonomy stack may drive. An operator switches
// modes through services; a request that makes no sense in the current mode,
// such as resuming while in manual mode, is rejected.

namespace drive_mode
{
// Events
struct Engage
{
};
struct Pause
{
};
struct Resume
{
};
struct Disengage
{
};

// States
struct Manual
{
};
struct Autonomous
{
};
struct Paused
{
};

// Everything the machine does to the outside world
class Outputs
{
public:
  virtual ~Outputs() = default;
  virtual void enable_autonomy(bool enabled) = 0;
};

// Actions
struct EnableAutonomy
{
  void operator()(Outputs & outputs) const { outputs.enable_autonomy(true); }
};
struct DisableAutonomy
{
  void operator()(Outputs & outputs) const { outputs.enable_autonomy(false); }
};

struct DriveMode
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::on_entry;
    using boost::sml::state;

    // clang-format off
    return boost::sml::make_transition_table(
      *state<Manual> + on_entry<boost::sml::_> / DisableAutonomy{},
      state<Manual> + event<Engage> = state<Autonomous>,

      state<Autonomous> + on_entry<boost::sml::_> / EnableAutonomy{},
      state<Autonomous> + event<Pause> = state<Paused>,
      state<Autonomous> + event<Disengage> = state<Manual>,

      state<Paused> + on_entry<boost::sml::_> / DisableAutonomy{},
      state<Paused> + event<Resume> = state<Autonomous>,
      state<Paused> + event<Disengage> = state<Manual>
    );
    // clang-format on
  }
};
}  // namespace drive_mode

#endif  // SML_ROS2_EXAMPLES__DRIVE_MODE_HPP_

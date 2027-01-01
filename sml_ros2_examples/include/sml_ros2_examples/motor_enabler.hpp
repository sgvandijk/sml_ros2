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

#ifndef SML_ROS2_EXAMPLES__MOTOR_ENABLER_HPP_
#define SML_ROS2_EXAMPLES__MOTOR_ENABLER_HPP_

#include "boost/sml.hpp"

// Brings up a robot's motors at startup by asking the motor driver to enable
// them, and keeps retrying until it succeeds. Whether the driver refused, was
// not running or did not answer in time, the machine sees the same failure.

namespace motor_enabler
{
// Events
struct MotorsEnabled
{
};
struct EnableFailed
{
};
struct Retry
{
};

// States
struct Enabling
{
};
struct Ready
{
};
struct Failed
{
};

// Everything the machine does to the outside world
class Outputs
{
public:
  virtual ~Outputs() = default;
  // The outcome comes back later as MotorsEnabled or EnableFailed
  virtual void request_enable() = 0;
};

// Actions
struct RequestEnable
{
  void operator()(Outputs & outputs) const { outputs.request_enable(); }
};

struct MotorEnabler
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::on_entry;
    using boost::sml::state;

    // clang-format off
    return boost::sml::make_transition_table(
      *state<Enabling> + on_entry<boost::sml::_> / RequestEnable{},
      state<Enabling> + event<MotorsEnabled> = state<Ready>,
      state<Enabling> + event<EnableFailed> = state<Failed>,

      state<Failed> + event<Retry> = state<Enabling>
    );
    // clang-format on
  }
};
}  // namespace motor_enabler

#endif  // SML_ROS2_EXAMPLES__MOTOR_ENABLER_HPP_

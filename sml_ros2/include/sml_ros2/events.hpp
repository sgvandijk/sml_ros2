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

#ifndef SML_ROS2__EVENTS_HPP_
#define SML_ROS2__EVENTS_HPP_

// Generic events produced by the library. They only use the member types of
// the ROS interfaces (Msg, S::Response, A::Goal, A::Result, A::Feedback), so state
// machines can use them without depending on rclcpp.

#include <optional>

namespace sml_ros2
{
template <class Msg>
struct Received
{
  Msg msg;
};

struct Tick
{
};

template <class State>
struct Timeout
{
};

template <class Service>
struct ServiceResponse
{
  typename Service::Response response;
};

enum class ServiceFailureReason
{
  Unavailable,
  TimedOut,
};

template <class Service>
struct ServiceFailed
{
  ServiceFailureReason reason;
};

// For logging, e.g. "timed out"
inline char const * to_string(ServiceFailureReason reason)
{
  switch (reason) {
    case ServiceFailureReason::Unavailable:
      return "unavailable";
    case ServiceFailureReason::TimedOut:
      break;
  }
  return "timed out";
}

template <class Action>
struct ActionFeedback
{
  typename Action::Feedback feedback;
};

template <class Action>
struct ActionSucceeded
{
  typename Action::Result result;
};

enum class ActionFailureReason
{
  Unavailable,
  Rejected,
  Aborted,
  Canceled,  // by someone other than the trigger that sent the goal
  TimedOut,
};

template <class Action>
struct ActionFailed
{
  ActionFailureReason reason;
  // What the server sent with an aborted or canceled goal
  std::optional<typename Action::Result> result;
};

// For logging, e.g. "timed out"
inline char const * to_string(ActionFailureReason reason)
{
  switch (reason) {
    case ActionFailureReason::Unavailable:
      return "unavailable";
    case ActionFailureReason::Rejected:
      return "rejected";
    case ActionFailureReason::Aborted:
      return "aborted";
    case ActionFailureReason::Canceled:
      return "canceled";
    case ActionFailureReason::TimedOut:
      break;
  }
  return "timed out";
}

// Sent by ActionServer

template <class Action>
struct GoalReceived
{
  typename Action::Goal goal;
};

template <class Action>
struct CancelRequested
{
};
}  // namespace sml_ros2

#endif  // SML_ROS2__EVENTS_HPP_

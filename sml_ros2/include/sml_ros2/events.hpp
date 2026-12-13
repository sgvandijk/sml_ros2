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

template <class Service>
struct ServiceUnavailable
{
};

template <class Service>
struct ServiceTimedOut
{
};

template <class Action>
struct ActionUnavailable
{
};

template <class Action>
struct ActionRejected
{
};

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

template <class Action>
struct ActionAborted
{
  typename Action::Result result;
};

template <class Action>
struct ActionCanceled
{
};

template <class Action>
struct ActionTimedOut
{
};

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

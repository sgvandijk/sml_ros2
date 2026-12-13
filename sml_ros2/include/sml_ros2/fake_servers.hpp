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

#ifndef SML_ROS2__FAKE_SERVERS_HPP_
#define SML_ROS2__FAKE_SERVERS_HPP_

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/service.hpp"
#include "rclcpp_action/create_server.hpp"
#include "rclcpp_action/server.hpp"

// Stand-ins for the servers a node under test calls, so a test can check the
// node's wiring without the real servers running. Both record what they
// receive and are meant for a single-threaded executor.

namespace sml_ros2
{
// Accepts goals and leaves them running until the test ends them
template <class Action>
class FakeActionServer
{
public:
  using Goal = typename Action::Goal;
  using Result = typename Action::Result;
  using Feedback = typename Action::Feedback;

  template <class Node>
  FakeActionServer(Node & node, std::string const & name)
  : server_{rclcpp_action::create_server<Action>(
      node.get_node_base_interface(), node.get_node_clock_interface(),
      node.get_node_logging_interface(), node.get_node_waitables_interface(), name,
      [this](rclcpp_action::GoalUUID const &, std::shared_ptr<Goal const> goal) {
        goals_.push_back(*goal);
        return accept_goals_ ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                             : rclcpp_action::GoalResponse::REJECT;
      },
      [this](std::shared_ptr<GoalHandle> const &) {
        ++cancel_requests_;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GoalHandle> handle) { goal_handle_ = std::move(handle); })}
  {
  }

  FakeActionServer(FakeActionServer const &) = delete;
  FakeActionServer & operator=(FakeActionServer const &) = delete;

  // Every goal received, accepted or not
  std::vector<Goal> const & goals() const { return goals_; }
  int cancel_requests() const { return cancel_requests_; }
  void reject_goals() { accept_goals_ = false; }

  // These act on the last accepted goal
  void publish_feedback(Feedback feedback)
  {
    current().publish_feedback(std::make_shared<Feedback>(std::move(feedback)));
  }
  void succeed(Result result) { current().succeed(std::make_shared<Result>(std::move(result))); }
  void abort(Result result) { current().abort(std::make_shared<Result>(std::move(result))); }
  // Only after a cancel request
  void canceled(Result result) { current().canceled(std::make_shared<Result>(std::move(result))); }

private:
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

  GoalHandle & current()
  {
    if (!goal_handle_) {
      throw std::logic_error{"FakeActionServer has not accepted a goal yet"};
    }
    return *goal_handle_;
  }

  std::vector<Goal> goals_;
  int cancel_requests_ = 0;
  bool accept_goals_ = true;
  std::shared_ptr<GoalHandle> goal_handle_;
  // Last, as its callbacks use the members above
  typename rclcpp_action::Server<Action>::SharedPtr server_;
};

// Answers every request with the same response, until told to stop
template <class Service>
class FakeService
{
public:
  using Request = typename Service::Request;
  using Response = typename Service::Response;

  template <class Node>
  FakeService(Node & node, std::string const & name, Response response = Response{})
  : response_{std::move(response)},
    server_{node.template create_service<Service>(
      name,
      [this](
        std::shared_ptr<rmw_request_id_t> const header, std::shared_ptr<Request> const request) {
        requests_.push_back(*request);
        if (responding_) {
          server_->send_response(*header, response_);
        }
      })}
  {
  }

  FakeService(FakeService const &) = delete;
  FakeService & operator=(FakeService const &) = delete;

  std::vector<Request> const & requests() const { return requests_; }
  void respond_with(Response response) { response_ = std::move(response); }
  // Later requests get no response, as from a server that hangs
  void stop_responding() { responding_ = false; }

private:
  std::vector<Request> requests_;
  Response response_;
  bool responding_ = true;
  // Last, as its callback uses the members above
  typename rclcpp::Service<Service>::SharedPtr server_;
};
}  // namespace sml_ros2

#endif  // SML_ROS2__FAKE_SERVERS_HPP_

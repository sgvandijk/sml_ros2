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

#include <chrono>
#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sml_ros2/action_trigger.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2/service_trigger.hpp"
#include "sml_ros2_examples/recovery.hpp"

namespace recovery
{
// A costmap that could not be cleared is logged, and navigation tries again
// regardless
auto clear_events(rclcpp::Logger const & logger)
{
  using ClearEntireCostmap = nav2_msgs::srv::ClearEntireCostmap;
  return sml_ros2::ServiceEvents<ClearEntireCostmap>{}
    .on_response([](auto const &) { return CostmapCleared{}; })
    .on_failed([logger](sml_ros2::ServiceFailed<ClearEntireCostmap> const & failure) {
      RCLCPP_WARN(logger, "Clearing the costmap %s", sml_ros2::to_string(failure.reason));
      return CostmapCleared{};
    });
}

// Takes goals on `goal_pose`, sends them to Nav2's `navigate_to_pose` action,
// and clears Nav2's costmaps between tries.
class RecoveryNode : public rclcpp::Node, public Ports
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using ClearEntireCostmap = nav2_msgs::srv::ClearEntireCostmap;
  using PoseStamped = geometry_msgs::msg::PoseStamped;

  RecoveryNode()
  : Node{"recovery"},
    retries_{static_cast<int>(declare_parameter("max_retries", 2))},
    clear_timeout_{declare_parameter("clear_timeout", 5.0)},
    machine_{*this, *this, retries_},
    navigate_{
      machine_, *this, "navigate_to_pose",
      sml_ros2::ActionEvents<NavigateToPose>{}
        .on_succeeded([](auto const &) { return NavigationSucceeded{}; })
        .on_failed([this](sml_ros2::ActionFailed<NavigateToPose> const & failure) {
          RCLCPP_WARN(get_logger(), "Navigation %s", sml_ros2::to_string(failure.reason));
          return NavigationFailed{};
        })},
    clear_local_{
      machine_, *this, "local_costmap/clear_entirely_local_costmap", clear_events(get_logger())},
    clear_global_{
      machine_, *this, "global_costmap/clear_entirely_global_costmap", clear_events(get_logger())}
  {
    sml_ros2::bind_subscription<PoseStamped>(
      machine_, *this, "goal_pose", 10, [this](PoseStamped const & goal) {
        goal_ = goal;
        return GoalReceived{};
      });
    sml_ros2::publish_status(machine_, *this, "~/state", std::chrono::seconds{1});
    sml_ros2::serve_description(machine_, *this);
    machine_.start();
  }

  // Before the members that the ports use are destroyed
  ~RecoveryNode() override { machine_.close(); }

  void navigate() override { navigate_.send(NavigateToPose::Goal{}.set__pose(goal_)); }

  void clear_costmap(Costmap costmap) override
  {
    auto & clear = costmap == Costmap::Local ? clear_local_ : clear_global_;
    clear.call(ClearEntireCostmap::Request{}, clear_timeout_);
  }

  void give_up() override
  {
    RCLCPP_ERROR(get_logger(), "Giving up on the goal after %d retries", retries_.max);
  }

private:
  Retries retries_;
  std::chrono::duration<double> clear_timeout_;
  PoseStamped goal_;
  sml_ros2::Machine<RecoveryWithStructs, Ports, Retries> machine_;
  sml_ros2::ActionTrigger<NavigateToPose> navigate_;
  sml_ros2::ServiceTrigger<ClearEntireCostmap> clear_local_;
  sml_ros2::ServiceTrigger<ClearEntireCostmap> clear_global_;
};
}  // namespace recovery

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<recovery::RecoveryNode>());
  rclcpp::shutdown();
  return 0;
}

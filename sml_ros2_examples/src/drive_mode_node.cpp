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

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2_examples/drive_mode.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace
{
using namespace std::chrono_literals;
using std_msgs::msg::Bool;
using std_srvs::srv::Trigger;

// Offers ~/engage, ~/pause, ~/resume and ~/disengage, publishes whether
// autonomy may drive on `autonomy_enabled`, and implements the machine's
// ports.
class DriveModeNode : public rclcpp::Node, public drive_mode::Ports
{
public:
  DriveModeNode()
  : Node{"drive_mode"},
    autonomy_publisher_{
      create_publisher<Bool>("autonomy_enabled", rclcpp::QoS{1}.transient_local())},
    machine_{*this, *this}
  {
    bind_request("~/engage", drive_mode::Engage{});
    bind_request("~/pause", drive_mode::Pause{});
    bind_request("~/resume", drive_mode::Resume{});
    bind_request("~/disengage", drive_mode::Disengage{});
    sml_ros2::publish_status(machine_, *this, "~/state", 1s);
    sml_ros2::serve_description(machine_, *this);
    machine_.start();
  }

  // Before the members that the ports use are destroyed
  ~DriveModeNode() override { machine_.close(); }

  void enable_autonomy(bool enabled) override
  {
    autonomy_publisher_->publish(Bool{}.set__data(enabled));
  }

private:
  template <class Event>
  void bind_request(std::string const & name, Event event)
  {
    sml_ros2::bind_service<Trigger>(
      machine_, *this, name, [event](Trigger::Request const &) { return event; },
      [](bool accepted, Trigger::Response & response) {
        response.success = accepted;
        response.message = accepted ? "OK" : "Not possible in the current mode";
      });
  }

  rclcpp::Publisher<Bool>::SharedPtr autonomy_publisher_;
  sml_ros2::Machine<drive_mode::DriveMode, drive_mode::Ports> machine_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriveModeNode>());
  rclcpp::shutdown();
  return 0;
}

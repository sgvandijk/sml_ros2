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

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/introspection.hpp"
#include "sml_ros2/machine.hpp"
#include "sml_ros2_examples/speed_limiter.hpp"
#include "std_msgs/msg/float64.hpp"

namespace
{
using namespace std::chrono_literals;
using sensor_msgs::msg::Range;
using std_msgs::msg::Float64;

// Subscribes to `range`, publishes the allowed speed on `max_speed`, and
// implements the machine's ports.
class SpeedLimiterNode : public rclcpp::Node, public speed_limiter::Ports
{
public:
  SpeedLimiterNode()
  : Node{"speed_limiter"},
    context_{
      declare_parameter("near_distance", 2.0),
      declare_parameter("close_distance", 0.5),
      declare_parameter("cruise_speed", 1.5),
      declare_parameter("slow_speed", 0.3),
    },
    max_speed_publisher_{create_publisher<Float64>("max_speed", rclcpp::QoS{1}.transient_local())},
    machine_{*this, *this, context_}
  {
    // Create a subscription and bind it to an event
    sml_ros2::bind_subscription<Range>(
      machine_, *this, "range", rclcpp::SensorDataQoS(),
      [this](Range const & msg) { return speed_limiter::classify(msg.range, context_); });

    // Set up state machine introspection interfaces
    sml_ros2::publish_status(machine_, *this, "~/state", 1s);
    sml_ros2::serve_description(machine_, *this);

    machine_.start();
  }

  // Before the members that the ports use are destroyed
  ~SpeedLimiterNode() override { machine_.close(); }

  // Port implementation that can be triggered by an event
  void limit_speed(double max_speed) override
  {
    max_speed_publisher_->publish(Float64{}.set__data(max_speed));
  }

private:
  speed_limiter::Context context_;
  rclcpp::Publisher<Float64>::SharedPtr max_speed_publisher_;
  sml_ros2::Machine<speed_limiter::SpeedLimiter, speed_limiter::Ports, speed_limiter::Context>
    machine_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SpeedLimiterNode>());
  rclcpp::shutdown();
  return 0;
}

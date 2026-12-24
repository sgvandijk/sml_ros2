# Copyright 2026 Sander van Dijk
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Run the patrol example with a simulated robot, for Lichtblick or Foxglove to connect to."""

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

CHARGER = {'charger.x': 3.0, 'charger.y': -2.0}
ROUTE = [(6.0, 0.0), (6.0, 6.0), (0.0, 6.0), (0.0, 0.0)]


def generate_launch_description():
    poses = ', '.join(f'{{pose: {{position: {{x: {x}, y: {y}}}}}}}' for x, y in ROUTE)
    return LaunchDescription([
        Node(
            package='sml_ros2_examples',
            executable='simulated_robot',
            parameters=[CHARGER],
        ),
        Node(
            package='sml_ros2_examples',
            executable='patrol',
            parameters=[CHARGER],
            output='screen',
        ),
        # Starts a new patrol shortly after each one ends
        ExecuteProcess(
            cmd=[
                'ros2', 'action', 'send_goal', '/patrol',
                'nav2_msgs/action/FollowWaypoints', f'{{poses: [{poses}]}}',
            ],
            respawn=True,
            respawn_delay=3.0,
            output='log',
        ),
        Node(package='foxglove_bridge', executable='foxglove_bridge', output='log'),
    ])

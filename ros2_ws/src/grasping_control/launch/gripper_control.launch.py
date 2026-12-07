# Copyright 2026 Aditya Bhatia
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""
Launch a simulated gripper with the gripper command gateway.

    ros2 launch grasping_control gripper_control.launch.py system:=<gripper> [object:=<name>]

Includes grasping_simulation's simulation.launch.py with the same ``system``
and ``object`` and starts the gateway for that gripper. Clients command
the gripper through ``/gripper/command``.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIMULATION_LAUNCH = (
    Path(get_package_share_directory('grasping_simulation')) / 'launch' / 'simulation.launch.py'
)


def generate_launch_description() -> LaunchDescription:
    """Include the simulation and start the gateway."""
    return LaunchDescription(
        [
            DeclareLaunchArgument('system', description='Simulated gripper'),
            DeclareLaunchArgument(
                'object', default_value='', description='Grasp test object (optional)'
            ),
            DeclareLaunchArgument(
                'limits_file',
                default_value='',
                description='Gripper limits YAML; empty for the installed config/grippers.yaml',
            ),
            IncludeLaunchDescription(
                str(SIMULATION_LAUNCH),
                launch_arguments={
                    'system': LaunchConfiguration('system'),
                    'object': LaunchConfiguration('object'),
                }.items(),
            ),
            Node(
                package='grasping_control',
                executable='gripper_command_gateway',
                parameters=[
                    {
                        'gripper': LaunchConfiguration('system'),
                        'limits_file': LaunchConfiguration('limits_file'),
                        'use_sim_time': True,
                    }
                ],
                output='screen',
            ),
        ]
    )

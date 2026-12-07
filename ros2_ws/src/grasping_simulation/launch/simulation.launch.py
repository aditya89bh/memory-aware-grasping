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
Launch a simulated system: MuJoCo through ros2_control, headless by default.

    ros2 launch grasping_simulation simulation.launch.py system:=<name>

Starts robot_state_publisher, the mujoco_ros2_control node and the system's
controllers. The launch exits if the simulation node exits.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))

# Simulated systems: robot description (xacro), controller configuration and
# the controllers to start, in order.
SYSTEMS: dict[str, dict[str, object]] = {
    'slider_fixture': {
        'description': 'urdf/fixtures/slider.urdf.xacro',
        'controllers_file': 'config/fixtures/slider_controllers.yaml',
        'controllers': ['joint_state_broadcaster', 'position_controller'],
    },
}


def _launch_setup(context: LaunchContext) -> list[LaunchDescriptionEntity]:
    system = LaunchConfiguration('system').perform(context)
    if system not in SYSTEMS:
        raise ValueError(f'unknown system {system!r}; choose one of {sorted(SYSTEMS)}')
    config = SYSTEMS[system]
    headless = LaunchConfiguration('headless').perform(context)
    sim_speed_factor = LaunchConfiguration('sim_speed_factor').perform(context)
    controllers_file = str(PACKAGE_SHARE / str(config['controllers_file']))

    # Expand xacro here so that errors fail the launch immediately.
    description = xacro.process_file(
        str(PACKAGE_SHARE / str(config['description'])),
        mappings={'headless': headless, 'sim_speed_factor': sim_speed_factor},
    ).toxml()
    robot_description = {'robot_description': ParameterValue(description, value_type=str)}

    controllers = config['controllers']
    assert isinstance(controllers, list)
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[robot_description, {'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='mujoco_ros2_control',
            executable='ros2_control_node',
            parameters=[{'use_sim_time': True}, controllers_file],
            output='screen',
            emulate_tty=True,
            on_exit=Shutdown(reason='simulation node exited'),
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                *controllers,
                '--param-file',
                controllers_file,
                '--controller-manager-timeout',
                LaunchConfiguration('controller_manager_timeout').perform(context),
            ],
            output='screen',
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    """Declare the launch arguments and the simulation nodes."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'system',
                description=f'Simulated system: one of {sorted(SYSTEMS)}',
            ),
            DeclareLaunchArgument(
                'headless',
                default_value='true',
                description='Run MuJoCo without a viewer window',
            ),
            DeclareLaunchArgument(
                'sim_speed_factor',
                default_value='1.0',
                description='Simulation speed relative to wall-clock time',
            ),
            DeclareLaunchArgument(
                'controller_manager_timeout',
                default_value='60',
                description='Seconds the controller spawner waits for the controller manager',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )

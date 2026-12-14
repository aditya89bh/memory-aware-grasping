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
Launch the conventional grasping application on a simulated gripper.

    ros2 launch grasping_control conventional_grasp.launch.py system:=<gripper>
        [object:=<name>] [object_category:=<category>] [trials:=<n>]
        [release_after:=true|false] [record_file:=<path>] [experience_db:=<path>]
        [policy:=conventional|adaptive|memory_aware] [adaptive_config_file:=<path>]
        [memory_db:=<path>] [memory_config_file:=<path>] [task_file:=<path>]
        [namespace:=<ns>]
        [simulation:=true|false]

With ``simulation:=true`` (default) it includes gripper_control.launch.py
with ``actuation:=force_pid``, the simulation the conventional profiles are
tuned for (trajectory backend), and starts the ``conventional_grasp`` node.
With ``simulation:=false`` it starts only the node, for a gateway that is
already running. The node runs its trials, records them and exits; the
launch shuts down with it.

The node can be put in a ``namespace``; the gateway's action, readiness
service and outcome topic and the joint states topic are parameters
(``command_action``, ``ready_service``, ``outcomes_topic``,
``joint_states_topic``), absolute by default. ``object`` places a test object
in the simulation (simulator side); ``object_category`` is what the task
declares to the application. The two are separate on purpose: the
application never reads the simulated object.

``policy`` selects the controller (05A C21): ``conventional`` (default,
unchanged), ``adaptive`` or ``memory_aware``. ``memory_db`` is the history
the memory-aware policy reads and records its decisions in; empty (the
default) disables memory, and the memory-aware policy then runs the
frozen adaptive controller. ``task_file`` holds what the task declares
about the object and environment.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

GRIPPER_CONTROL_LAUNCH = (
    Path(get_package_share_directory('grasping_control')) / 'launch' / 'gripper_control.launch.py'
)
GRIPPERS = ('franka_hand', 'robotiq_2f85')
NAMES = {
    'command_action': '/gripper/command',
    'ready_service': '/gripper/ready',
    'outcomes_topic': '/gripper/command_outcomes',
    'joint_states_topic': '/joint_states',
}
TRUE = ('true', '1', 'yes')


def _flag(context: LaunchContext, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).strip().lower() in TRUE


def _launch_setup(context: LaunchContext) -> list[LaunchDescriptionEntity]:
    system = LaunchConfiguration('system').perform(context)
    if system not in GRIPPERS:
        raise ValueError(f'unknown gripper {system!r}; choose one of {list(GRIPPERS)}')
    entities: list[LaunchDescriptionEntity] = []
    if _flag(context, 'simulation'):
        entities.append(
            IncludeLaunchDescription(
                str(GRIPPER_CONTROL_LAUNCH),
                launch_arguments={
                    'system': system,
                    'object': LaunchConfiguration('object').perform(context),
                    'actuation': 'force_pid',
                }.items(),
            )
        )
    parameters: dict[str, object] = {
        'gripper': system,
        'backend': 'trajectory',
        'object_category': LaunchConfiguration('object_category').perform(context),
        'trials': int(LaunchConfiguration('trials').perform(context)),
        'trial_prefix': LaunchConfiguration('trial_prefix').perform(context),
        'release_after': _flag(context, 'release_after'),
        'record_file': LaunchConfiguration('record_file').perform(context),
        'experience_db': LaunchConfiguration('experience_db').perform(context),
        'profiles_file': LaunchConfiguration('profiles_file').perform(context),
        'policy': LaunchConfiguration('policy').perform(context),
        'adaptive_config_file': LaunchConfiguration('adaptive_config_file').perform(context),
        'memory_db': LaunchConfiguration('memory_db').perform(context),
        'memory_config_file': LaunchConfiguration('memory_config_file').perform(context),
        'task_file': LaunchConfiguration('task_file').perform(context),
        'repository': LaunchConfiguration('repository').perform(context),
        'startup_timeout_s': float(LaunchConfiguration('startup_timeout_s').perform(context)),
        'use_sim_time': _flag(context, 'simulation') or _flag(context, 'use_sim_time'),
    }
    parameters.update({name: LaunchConfiguration(name).perform(context) for name in NAMES})
    application = Node(
        package='grasping_control',
        executable='conventional_grasp',
        name='conventional_grasp',
        namespace=LaunchConfiguration('namespace').perform(context),
        parameters=[parameters],
        output='screen',
    )
    entities.append(application)
    entities.append(
        RegisterEventHandler(
            OnProcessExit(target_action=application, on_exit=[EmitEvent(event=Shutdown())])
        )
    )
    return entities


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments; start the simulation (optional) and the application."""
    arguments = [
        DeclareLaunchArgument('system', description=f'Simulated gripper: {list(GRIPPERS)}'),
        DeclareLaunchArgument('object', default_value='', description='Simulated test object'),
        DeclareLaunchArgument(
            'object_category',
            default_value='',
            description='Object category the task declares (empty: the fallback profile)',
        ),
        DeclareLaunchArgument('trials', default_value='1'),
        DeclareLaunchArgument('trial_prefix', default_value='trial'),
        DeclareLaunchArgument(
            'release_after',
            default_value='false',
            description='Release after each grasp (needed for more than one trial)',
        ),
        DeclareLaunchArgument(
            'record_file', default_value='', description='JSON Lines trial records (optional)'
        ),
        DeclareLaunchArgument(
            'experience_db',
            default_value='',
            description='SQLite experience store (optional; empty: not recorded)',
        ),
        DeclareLaunchArgument(
            'profiles_file', default_value='', description='Profile file (empty: installed)'
        ),
        DeclareLaunchArgument(
            'policy',
            default_value='conventional',
            description='Controller: conventional, adaptive or memory_aware',
        ),
        DeclareLaunchArgument(
            'adaptive_config_file',
            default_value='',
            description='Frozen adaptive configuration (empty: installed)',
        ),
        DeclareLaunchArgument(
            'memory_db',
            default_value='',
            description='Experience history of the memory_aware policy (empty: memory off)',
        ),
        DeclareLaunchArgument(
            'memory_config_file',
            default_value='',
            description='Memory selection configuration (empty: installed)',
        ),
        DeclareLaunchArgument(
            'task_file',
            default_value='',
            description='YAML task declarations: object and environment (optional)',
        ),
        DeclareLaunchArgument(
            'repository', default_value='', description='Git checkout whose commit is recorded'
        ),
        DeclareLaunchArgument('startup_timeout_s', default_value='60.0'),
        DeclareLaunchArgument('namespace', default_value='', description='Application namespace'),
        DeclareLaunchArgument(
            'simulation',
            default_value='true',
            description='Start the force_pid simulation and the gateway',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock without starting the simulation (simulation:=false)',
        ),
    ]
    arguments += [
        DeclareLaunchArgument(name, default_value=value) for name, value in NAMES.items()
    ]
    return LaunchDescription([*arguments, OpaqueFunction(function=_launch_setup)])

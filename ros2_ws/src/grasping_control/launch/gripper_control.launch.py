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

    ros2 launch grasping_control gripper_control.launch.py system:=<gripper>
        [object:=<name>] [actuation:=servo|force_pid] [evaluator_tools:=true]
        [support:=free|anchored] [experimental_stop:=true]
        [experimental_sensing:=true [sensing_seed:=<int>]] [operator_view:=true]

Includes grasping_simulation's simulation.launch.py with the same ``system``,
``object``, ``actuation``, ``evaluator_tools``, ``support`` and the
experimental options (``experimental_stop``, ``experimental_sensing``,
``sensing_seed``, ``operator_view``) and starts the
gateway for that gripper with the matching backend: ``force_pid`` uses the
trajectory backend (speed and effort inputs), ``servo`` the parallel_gripper
backend. Without ``actuation``, each
gripper uses its default (ACTUATION below). Clients command the gripper
through ``/gripper/command``.

With ``application_domain:=<id>`` (a ROS 2 domain other than the launch's
ROS_DOMAIN_ID), a domain_bridge also forwards the policy-visible topics,
and only those, to that domain (prototype of evaluator isolation; topics
only, no command path; see evaluator-separation.md in docs/simulation).
"""

import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from grasping_simulation.observations import bridge_configuration
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

SIMULATION_LAUNCH = (
    Path(get_package_share_directory('grasping_simulation')) / 'launch' / 'simulation.launch.py'
)
# Default actuation per gripper: the force-actuated model where one exists.
ACTUATION = {'franka_hand': 'force_pid', 'robotiq_2f85': 'force_pid'}
BACKEND = {'force_pid': 'trajectory', 'servo': 'parallel_gripper'}


def _launch_setup(context: LaunchContext) -> list[LaunchDescriptionEntity]:
    system = LaunchConfiguration('system').perform(context)
    if system not in ACTUATION:
        raise ValueError(f'unknown gripper {system!r}; choose one of {sorted(ACTUATION)}')
    actuation = LaunchConfiguration('actuation').perform(context) or ACTUATION[system]
    if actuation not in BACKEND:
        raise ValueError(f'unknown actuation {actuation!r}; choose one of {sorted(BACKEND)}')
    entities: list[LaunchDescriptionEntity] = [
        IncludeLaunchDescription(
            str(SIMULATION_LAUNCH),
            launch_arguments={
                'system': system,
                'object': LaunchConfiguration('object').perform(context),
                'actuation': actuation,
                'evaluator_tools': LaunchConfiguration('evaluator_tools').perform(context),
                'support': LaunchConfiguration('support').perform(context),
                'experimental_stop': LaunchConfiguration('experimental_stop').perform(context),
                'experimental_sensing': LaunchConfiguration('experimental_sensing').perform(
                    context
                ),
                'sensing_seed': LaunchConfiguration('sensing_seed').perform(context),
                'sensing_occluder': LaunchConfiguration('sensing_occluder').perform(context),
                'operator_view': LaunchConfiguration('operator_view').perform(context),
            }.items(),
        ),
        Node(
            package='grasping_control',
            executable='gripper_command_gateway',
            parameters=[
                {
                    'gripper': system,
                    'backend': BACKEND[actuation],
                    'limits_file': LaunchConfiguration('limits_file').perform(context),
                    'use_sim_time': True,
                }
            ],
            output='screen',
        ),
    ]
    application_domain = LaunchConfiguration('application_domain').perform(context)
    if application_domain:
        entities.append(_policy_bridge(int(application_domain)))
    return entities


def _policy_bridge(application_domain: int) -> Node:
    """Forward the policy-visible topics to ``application_domain``."""
    simulation_domain = int(os.environ.get('ROS_DOMAIN_ID', '0') or '0')
    configuration = bridge_configuration(simulation_domain, application_domain)
    with tempfile.NamedTemporaryFile(
        'w', prefix='policy_bridge_', suffix='.yaml', delete=False
    ) as file:
        yaml.safe_dump(configuration, file)
    return Node(
        package='domain_bridge', executable='domain_bridge', arguments=[file.name], output='log'
    )


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments; include the simulation and start the gateway."""
    return LaunchDescription(
        [
            DeclareLaunchArgument('system', description=f'Simulated gripper: {sorted(ACTUATION)}'),
            DeclareLaunchArgument(
                'object', default_value='', description='Grasp test object (optional)'
            ),
            DeclareLaunchArgument(
                'actuation',
                default_value='',
                description=f'servo or force_pid; default per gripper: {ACTUATION}',
            ),
            DeclareLaunchArgument(
                'limits_file',
                default_value='',
                description='Gripper limits YAML; empty for the installed config/grippers.yaml',
            ),
            DeclareLaunchArgument(
                'evaluator_tools',
                default_value='false',
                description='Removable support and external loads for evaluation (needs object)',
            ),
            DeclareLaunchArgument(
                'support',
                default_value='free',
                description='Removable support behaviour: free (scenario v1) or anchored (v2)',
            ),
            DeclareLaunchArgument(
                'experimental_stop',
                default_value='false',
                description='EXPERIMENTAL controller-level stop prototype (not supported)',
            ),
            DeclareLaunchArgument(
                'experimental_sensing',
                default_value='false',
                description='EXPERIMENTAL bench lasers and sensor model (needs object; '
                'not approved for production use)',
            ),
            DeclareLaunchArgument(
                'sensing_seed',
                default_value='0',
                description='Seed of the experimental sensor model noise',
            ),
            DeclareLaunchArgument(
                'sensing_occluder',
                default_value='',
                description='EXPERIMENTAL fault injection: occlude this bench beam '
                '(targeted sensor validation only)',
            ),
            DeclareLaunchArgument(
                'operator_view',
                default_value='false',
                description='EXPERIMENTAL operator camera for the confirmation pilot',
            ),
            DeclareLaunchArgument(
                'application_domain',
                default_value='',
                description='Forward the policy topics to this ROS 2 domain (optional)',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )

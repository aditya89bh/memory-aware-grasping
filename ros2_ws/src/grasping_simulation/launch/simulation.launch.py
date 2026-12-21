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

    ros2 launch grasping_simulation simulation.launch.py system:=<name> [object:=<name>]
        [actuation:=servo|force_pid] [evaluator_tools:=true] [support:=free|anchored]
        [experimental_stop:=true] [experimental_sensing:=true [sensing_seed:=<int>]]
        [operator_view:=true]

Starts robot_state_publisher, the mujoco_ros2_control node and the system's
controllers. The launch shuts down if the simulation node exits or if the
controllers cannot be started (for example because the hardware failed to
initialise); the failure is reported in the log. With ``object``, a gripper
scene is composed with a shared grasp test object (grasping_simulation.scenes)
and written to a temporary directory. ``actuation`` selects the gripper model
variant: ``servo`` (MuJoCo position servo, default) or ``force_pid`` (force
actuator with mujoco_ros2_control's position PID and
joint_trajectory_controller; docs/simulation/speed-control-design.md).
``evaluator_tools`` (with ``object``) prepares the scene for retention
evaluation: the pedestal becomes a removable free body (scenes.SUPPORT_BODY)
and the external wrench plugin is loaded; both are driven through the
services in grasping_simulation.observations.EVALUATOR_SERVICES.
``support`` (with ``evaluator_tools``) selects that body's behaviour
(scenes.SUPPORTS): ``free`` (default, scenario v1) or ``anchored``
(scenario v2).
``experimental_stop`` (force_pid only) also loads the EXPERIMENTAL
controller-level stop prototype, inactive (config/<system>/stop_controller.yaml,
grasping_simulation.experimental_stop); it is not a supported operation.
``experimental_sensing`` (with ``object``) adds the EXPERIMENTAL bench lasers
(grasping_simulation.retention_sensors): world-fixed rangefinders in the
scene, their rays published by the RangefinderLidarPlugin on topics internal
to the sensor model, and the bench_laser_sensor_model node, which publishes
the modelled observations (seeded by ``sensing_seed``) under
observations.EXPERIMENTAL_SENSING_NAMESPACE. Not approved for production use.
``operator_view`` (with ``object``) adds the EXPERIMENTAL operator camera
(scenes.OPERATOR_CAMERA) and loads the CameraPlugin, which renders it on
/operator_view/color for the operator-confirmation pilot only.
"""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from grasping_simulation import observations, scenes
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.events.process import ProcessExited
from launch.launch_description_entity import LaunchDescriptionEntity
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))

# Simulated systems: robot description (xacro), controller configuration and
# the controllers to start, in order. 'force_pid' holds the overrides of the
# force-actuated variant, if the system has one.
SYSTEMS: dict[str, dict[str, object]] = {
    'slider_fixture': {
        'description': 'urdf/fixtures/slider.urdf.xacro',
        'controllers_file': 'config/fixtures/slider_controllers.yaml',
        'controllers': ['joint_state_broadcaster', 'position_controller'],
    },
    'franka_hand': {
        'description': 'urdf/franka_hand.urdf.xacro',
        'controllers_file': 'config/franka_hand/controllers.yaml',
        'controllers': ['joint_state_broadcaster', 'gripper_controller'],
        'force_pid': {
            'controllers_file': 'config/franka_hand/controllers_force_pid.yaml',
            'pids_config_file': 'config/franka_hand/pids.yaml',
        },
    },
    'robotiq_2f85': {
        'description': 'urdf/robotiq_2f85.urdf.xacro',
        'controllers_file': 'config/robotiq_2f85/controllers.yaml',
        'controllers': ['joint_state_broadcaster', 'gripper_controller'],
        'force_pid': {
            'controllers_file': 'config/robotiq_2f85/controllers_force_pid.yaml',
            'pids_config_file': 'config/robotiq_2f85/pids.yaml',
        },
    },
}

# mujoco_ros2_control plugins loaded with evaluator_tools.
EVALUATOR_PLUGINS = 'config/evaluator_plugins.yaml'
BENCH_SENSOR_PLUGINS = 'config/bench_sensor_plugins.yaml'
OPERATOR_VIEW_PLUGINS = 'config/operator_view_plugins.yaml'


def _launch_setup(context: LaunchContext) -> list[LaunchDescriptionEntity]:
    system = LaunchConfiguration('system').perform(context)
    if system not in SYSTEMS:
        raise ValueError(f'unknown system {system!r}; choose one of {sorted(SYSTEMS)}')
    config = SYSTEMS[system]
    actuation = LaunchConfiguration('actuation').perform(context)
    if actuation not in scenes.ACTUATIONS:
        raise ValueError(f'unknown actuation {actuation!r}; choose one of {scenes.ACTUATIONS}')
    if actuation == 'force_pid':
        overrides = config.get('force_pid')
        if not isinstance(overrides, dict):
            raise ValueError(f'{system} has no force_pid variant')
        config = {**config, **overrides}
    headless = LaunchConfiguration('headless').perform(context)
    sim_speed_factor = LaunchConfiguration('sim_speed_factor').perform(context)
    controllers_file = str(PACKAGE_SHARE / str(config['controllers_file']))

    # Expand xacro here so that errors fail the launch immediately.
    mappings = {'headless': headless, 'sim_speed_factor': sim_speed_factor}
    mujoco_model = LaunchConfiguration('mujoco_model').perform(context)
    object_name = LaunchConfiguration('object').perform(context)
    evaluator_tools = _flag(LaunchConfiguration('evaluator_tools').perform(context))
    if evaluator_tools and not object_name:
        raise ValueError('evaluator_tools needs an object')
    support = LaunchConfiguration('support').perform(context)
    experimental_stop = _flag(LaunchConfiguration('experimental_stop').perform(context))
    if experimental_stop and actuation != 'force_pid':
        raise ValueError('experimental_stop needs actuation force_pid')
    stop_file = str(PACKAGE_SHARE / 'config' / system / 'stop_controller.yaml')
    experimental_sensing = _flag(LaunchConfiguration('experimental_sensing').perform(context))
    if experimental_sensing and not object_name:
        raise ValueError('experimental_sensing needs an object')
    sensing_seed = int(LaunchConfiguration('sensing_seed').perform(context))
    sensing_occluder = LaunchConfiguration('sensing_occluder').perform(context)
    if sensing_occluder and not experimental_sensing:
        raise ValueError('sensing_occluder needs experimental_sensing')
    operator_view = _flag(LaunchConfiguration('operator_view').perform(context))
    if operator_view and not object_name:
        raise ValueError('operator_view needs an object')
    if support != 'free' and not evaluator_tools:
        raise ValueError('support needs evaluator_tools')
    if object_name:
        if mujoco_model:
            raise ValueError('set either object or mujoco_model, not both')
        directory = Path(tempfile.mkdtemp(prefix='grasping_simulation_'))
        scene = scenes.write_scene(
            system,
            object_name,
            directory,
            actuation=actuation,
            removable_support=evaluator_tools,
            support=support,
            bench_sensors=experimental_sensing,
            operator_view=operator_view,
            bench_occluder=sensing_occluder,
        )
        mujoco_model = str(scene)
    elif not mujoco_model and actuation != 'servo':
        mujoco_model = str(PACKAGE_SHARE / 'mjcf' / scenes.gripper_scene_file(system, actuation))
    if mujoco_model:
        mappings['mujoco_model'] = mujoco_model
    if 'pids_config_file' in config:
        mappings['pids_config_file'] = str(PACKAGE_SHARE / str(config['pids_config_file']))
    description = xacro.process_file(
        str(PACKAGE_SHARE / str(config['description'])), mappings=mappings
    ).toxml()
    robot_description = {'robot_description': ParameterValue(description, value_type=str)}

    controllers = config['controllers']
    assert isinstance(controllers, list)
    spawner = Node(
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
    )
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
            parameters=[
                {'use_sim_time': True},
                controllers_file,
                *([str(PACKAGE_SHARE / EVALUATOR_PLUGINS)] if evaluator_tools else []),
                *([stop_file] if experimental_stop else []),
                *([str(PACKAGE_SHARE / BENCH_SENSOR_PLUGINS)] if experimental_sensing else []),
                *([str(PACKAGE_SHARE / OPERATOR_VIEW_PLUGINS)] if operator_view else []),
            ],
            # Simulator ground truth goes to the evaluator namespace, away from
            # the topics a controller may observe (grasping_simulation.observations).
            # The rule names the publishing node, so it does not apply to the
            # controllers in this process. controller_manager still warns that
            # remapping arguments are deprecated; no remap-free alternative
            # exists (docs/simulation/evaluator-separation.md).
            remappings=[
                (f'{observations.SIMULATOR_NODE}:{source}', target)
                for source, target in observations.EVALUATOR_REMAPPINGS.items()
            ],
            output='screen',
            emulate_tty=True,
            on_exit=Shutdown(reason='simulation node exited'),
        ),
        spawner,
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=_shutdown_on_failure)),
        *([_stop_spawner(stop_file, context)] if experimental_stop else []),
        *([_sensor_model(system, sensing_seed)] if experimental_sensing else []),
    ]


def _sensor_model(system: str, seed: int) -> Node:
    """Start the experimental bench laser sensor model (experimental_sensing)."""
    return Node(
        package='grasping_simulation',
        executable='bench_laser_sensor_model',
        parameters=[{'gripper': system, 'seed': seed, 'use_sim_time': True}],
        output='screen',
    )


def _stop_spawner(stop_file: str, context: LaunchContext) -> Node:
    """Load the experimental stop controller, inactive (experimental_stop)."""
    return Node(
        package='controller_manager',
        executable='spawner',
        name='stop_spawner',
        arguments=[
            'gripper_stop_controller',
            '--inactive',
            '--param-file',
            stop_file,
            '--controller-manager-timeout',
            LaunchConfiguration('controller_manager_timeout').perform(context),
        ],
        output='screen',
    )


def _flag(value: str) -> bool:
    if value.lower() not in ('true', 'false'):
        raise ValueError(f'expected true or false, not {value!r}')
    return value.lower() == 'true'


def _shutdown_on_failure(
    event: ProcessExited, context: LaunchContext
) -> list[LaunchDescriptionEntity]:
    # The mujoco_ros2_control node keeps running when its hardware fails to
    # initialise; a failed spawner is the observable symptom.
    if event.returncode == 0:
        return []
    return [Shutdown(reason=f'controller spawner failed (exit code {event.returncode})')]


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
                'mujoco_model',
                default_value='',
                description='MJCF scene to load instead of the system default '
                '(must contain the same joints and actuators)',
            ),
            DeclareLaunchArgument(
                'object',
                default_value='',
                description='Shared grasp test object to place between the fingers: '
                f'one of {sorted(scenes.OBJECTS)} (gripper systems only)',
            ),
            DeclareLaunchArgument(
                'actuation',
                default_value='servo',
                description=f'Gripper model variant: one of {list(scenes.ACTUATIONS)}',
            ),
            DeclareLaunchArgument(
                'evaluator_tools',
                default_value='false',
                description='Removable support and external-wrench service for evaluation '
                '(needs object)',
            ),
            DeclareLaunchArgument(
                'support',
                default_value='free',
                description='Removable support behaviour: free (scenario v1) or anchored (v2)',
            ),
            DeclareLaunchArgument(
                'experimental_stop',
                default_value='false',
                description='EXPERIMENTAL: load the controller-level stop prototype, inactive '
                '(force_pid only; not a supported operation)',
            ),
            DeclareLaunchArgument(
                'experimental_sensing',
                default_value='false',
                description='EXPERIMENTAL: bench lasers and their sensor model '
                '(needs object; not approved for production use)',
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
                '(laser_bottom or laser_side; targeted sensor validation only)',
            ),
            DeclareLaunchArgument(
                'operator_view',
                default_value='false',
                description='EXPERIMENTAL: operator camera for the confirmation pilot',
            ),
            DeclareLaunchArgument(
                'controller_manager_timeout',
                default_value='60',
                description='Seconds the controller spawner waits for the controller manager',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )

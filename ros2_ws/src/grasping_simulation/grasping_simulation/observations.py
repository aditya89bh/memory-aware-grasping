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
What the simulation exposes to a policy, and what only to an evaluator.

**Policy-visible observations** are what a real gripper system could also
provide, and are the only simulation data that application components
(the gripper command gateway, controllers, future policies) may use.

**Evaluator data** is simulator ground truth: the object's pose and twist,
and the MuJoCo actuator states and forces. It is published only under
EVALUATOR_NAMESPACE. Only evaluation code (tests, benchmarks) may read it.

The separation is a convention, checked by tests: no application node
subscribes to an evaluator topic, and application packages do not reference
it. It is not an access control or security mechanism; any ROS 2 process on
the graph can subscribe to any topic. See
docs/simulation/evaluator-separation.md.
"""

EVALUATOR_NAMESPACE = '/evaluator'

# The node, inside the ros2_control_node process, that publishes simulator
# state (mujoco_ros2_control 0.1.4).
SIMULATOR_NODE = 'mujoco_ros2_control_node'

# Topics that mujoco_ros2_control publishes under a fixed name, and where the
# launch file remaps them (node-scoped remapping of SIMULATOR_NODE).
EVALUATOR_REMAPPINGS = {
    '/mujoco_actuators_states': f'{EVALUATOR_NAMESPACE}/mujoco_actuators_states',
    # Evaluator tools: services that change the simulated world.
    f'/{SIMULATOR_NODE}/set_free_joint_state': f'{EVALUATOR_NAMESPACE}/set_free_joint_state',
    '/external_wrench/apply_wrench': f'{EVALUATOR_NAMESPACE}/apply_wrench',
    # The external-wrench plugin's visualisation of the evaluator's loads
    # (created as ~/wrench_markers on the simulator node).
    f'/{SIMULATOR_NODE}/wrench_markers': f'{EVALUATOR_NAMESPACE}/wrench_markers',
}

# Evaluator topics: (topic, message type, content).
EVALUATOR_TOPICS = {
    f'{EVALUATOR_NAMESPACE}/object_odometry': (
        'nav_msgs/msg/Odometry',
        'grasp object pose and twist (hardware parameter odom_topic)',
    ),
    f'{EVALUATOR_NAMESPACE}/mujoco_actuators_states': (
        'sensor_msgs/msg/JointState',
        'MuJoCo position, velocity and actuator force share per joint',
    ),
}

# Evaluator topics that exist only with evaluator_tools:=true (the
# ExternalWrenchPlugin): (topic, message type, content).
EVALUATOR_TOOL_TOPICS = {
    f'{EVALUATOR_NAMESPACE}/wrench_markers': (
        'visualization_msgs/msg/MarkerArray',
        "the evaluator's external loads, as arrows (ExternalWrenchPlugin)",
    ),
}

# Evaluator services: (service, type, effect). apply_wrench exists only when
# the simulation is launched with evaluator_tools:=true (ExternalWrenchPlugin).
EVALUATOR_SERVICES = {
    f'{EVALUATOR_NAMESPACE}/set_free_joint_state': (
        'mujoco_ros2_control_msgs/srv/SetFreeJointState',
        'set the pose and velocity of free bodies (grasp object, removable support)',
    ),
    f'{EVALUATOR_NAMESPACE}/apply_wrench': (
        'mujoco_ros2_control_msgs/srv/ApplyExternalWrench',
        'apply a wrench to a named body for a duration (external loads)',
    ),
}

# Simulation services that remain on the simulator node: they change the
# simulated world, so they are evaluator tools too, but existing tests call
# them under this name (docs/simulation/sensing-audit.md).
SIMULATOR_SERVICES = {
    f'/{SIMULATOR_NODE}/set_pause': 'pause or resume the simulation',
    f'/{SIMULATOR_NODE}/step_simulation': 'step a paused simulation',
    f'/{SIMULATOR_NODE}/reset_world': 'reset the simulated world',
}

# Policy-visible topics of the simulated gripper system: (topic, content).
POLICY_TOPICS = {
    '/joint_states': 'measured position of the actuated joints (velocity and effort NaN)',
    '/dynamic_joint_states': 'the exported state interfaces of the actuated joints',
    '/clock': 'simulation time',
    '/tf': 'link transforms from the measured joint positions',
    '/tf_static': 'fixed link transforms',
    '/robot_description': 'URDF of the gripper',
    '/gripper/command_rejections': 'why the gateway rejected a goal',
    '/gripper/command_outcomes': 'how a gateway goal ended, with the speed and effort applied',
}

# Message type of each policy-visible topic, for forwarding them to an
# application domain (bridge_configuration).
POLICY_TOPIC_TYPES = {
    '/joint_states': 'sensor_msgs/msg/JointState',
    '/dynamic_joint_states': 'control_msgs/msg/DynamicJointState',
    '/clock': 'rosgraph_msgs/msg/Clock',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/robot_description': 'std_msgs/msg/String',
    '/gripper/command_rejections': 'std_msgs/msg/String',
    '/gripper/command_outcomes': 'std_msgs/msg/String',
}

# Policy-visible actions and services: the gateway's interface.
POLICY_INTERFACES = {
    '/gripper/command': 'control_msgs/action/ParallelGripperCommand (gateway)',
    '/gripper/ready': 'std_srvs/srv/Trigger (gateway readiness)',
}

# The controller's own interfaces (its actions and their hidden topics),
# used by the gateway to execute goals. Commands and controller feedback,
# not simulator ground truth.
CONTROLLER_NAMESPACE = '/gripper_controller'

# EXPERIMENTAL bench sensors (05B, grasping_simulation.retention_sensors;
# only with experimental_sensing:=true). The ideal rays the simulator
# computes are sensor-model input: simulation-internal, read only by the
# sensor model node, never by an application or a confirmation monitor.
SENSOR_MODEL_NAMESPACE = '/sensor_model'
# The modelled bench sensor observations. Not policy-visible (not bridged,
# not a controller input): only an outcome-confirmation monitor reads them.
EXPERIMENTAL_SENSING_NAMESPACE = '/experimental_sensing'


def is_evaluator_topic(name: str) -> bool:
    """Return whether ``name`` is evaluator data."""
    return name == EVALUATOR_NAMESPACE or name.startswith(f'{EVALUATOR_NAMESPACE}/')


def is_sensor_model_topic(name: str) -> bool:
    """Return whether ``name`` is a simulator ray for the experimental sensor model."""
    return name == SENSOR_MODEL_NAMESPACE or name.startswith(f'{SENSOR_MODEL_NAMESPACE}/')


def bridge_configuration(from_domain: int, to_domain: int) -> dict[str, object]:
    """
    Return a domain_bridge configuration forwarding the policy topics only.

    The simulation (and its evaluator data) runs in ``from_domain``; nodes
    in ``to_domain`` see the policy-visible topics and nothing else. The
    configuration bridges topics only: domain_bridge 0.5.0 cannot forward
    actions or services from a configuration file, so the gateway's
    interface is not available in ``to_domain`` (see
    docs/simulation/evaluator-separation.md).
    """
    if from_domain == to_domain:
        raise ValueError(f'the application domain must differ from {from_domain}')
    return {
        'name': 'policy_bridge',
        'from_domain': from_domain,
        'to_domain': to_domain,
        'topics': {
            topic.lstrip('/'): {'type': message_type}
            for topic, message_type in POLICY_TOPIC_TYPES.items()
        },
    }

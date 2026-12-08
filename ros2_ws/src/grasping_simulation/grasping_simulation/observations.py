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

# Policy-visible actions and services: the gateway's interface.
POLICY_INTERFACES = {
    '/gripper/command': 'control_msgs/action/ParallelGripperCommand (gateway)',
    '/gripper/ready': 'std_srvs/srv/Trigger (gateway readiness)',
}

# The controller's own interfaces (its actions and their hidden topics),
# used by the gateway to execute goals. Commands and controller feedback,
# not simulator ground truth.
CONTROLLER_NAMESPACE = '/gripper_controller'


def is_evaluator_topic(name: str) -> bool:
    """Return whether ``name`` is evaluator data."""
    return name == EVALUATOR_NAMESPACE or name.startswith(f'{EVALUATOR_NAMESPACE}/')

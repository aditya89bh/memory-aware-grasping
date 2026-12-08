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
The command execution boundary of the gripper control stack.

**Supported path.** Application components command the gripper only through
the gripper command gateway (SUPPORTED_INTERFACES). The gateway validates
every goal and applies the gripper's limits, readiness checks and deadlines.

**Low-level paths.** The gateway itself uses the interfaces below to execute
goals. Nothing else in the supported stack may use them (checked by
test_execution_boundary.py and test_execution_boundary_ros.py). They remain
reachable by any ROS 2 process: this is a boundary between components of
this project, **not access control** (docs/simulation/control-hardening.md,
Bypass paths).
"""

from __future__ import annotations

SUPPORTED_INTERFACES = {
    '/gripper/command': 'ParallelGripperCommand action (validated, limited, bounded)',
    '/gripper/ready': 'Trigger service (readiness)',
}

# The node that may use LOW_LEVEL_INTERFACES.
GATEWAY_NODE = 'gripper_command_gateway'

CONTROLLER_NAMESPACE = '/gripper_controller'
SIMULATOR_NODE = '/mujoco_ros2_control_node'
CONTROLLER_MANAGER = '/controller_manager'

LOW_LEVEL_INTERFACES = {
    f'{CONTROLLER_NAMESPACE}/gripper_cmd': 'parallel_gripper_controller action (servo)',
    f'{CONTROLLER_NAMESPACE}/follow_joint_trajectory': 'joint_trajectory_controller action',
    f'{CONTROLLER_NAMESPACE}/joint_trajectory': 'joint_trajectory_controller topic',
    f'{SIMULATOR_NODE}/set_parameters': 'PID gains and output clamp (effort limit)',
    f'{SIMULATOR_NODE}/set_parameters_atomically': 'the same, atomically',
    f'{CONTROLLER_MANAGER}/switch_controller': 'activate or deactivate controllers',
    f'{CONTROLLER_MANAGER}/load_controller': 'load another controller',
    f'{CONTROLLER_MANAGER}/unload_controller': 'unload a controller',
}

# Gateway parameters read once at start-up. They are read-only, so a running
# gateway cannot be redirected to another controller, simulator node or
# gripper configuration. Only the timeouts can change at run time.
STARTUP_PARAMETERS = (
    'gripper',
    'limits_file',
    'backend',
    'controller_action',
    'controller_name',
    'controller_manager',
    'controller_status_timeout',
    'joint_state_timeout',
    'effort_parameters_node',
)


def is_low_level(name: str) -> bool:
    """Return whether a topic, service or action name is a low-level path."""
    return any(name == path or name.startswith(f'{path}/') for path in LOW_LEVEL_INTERFACES)

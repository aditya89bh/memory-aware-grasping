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
Feedback available from the simulated Robotiq 2F-85 through ROS 2.

Establishes which feedback signals exist and which do not. The real gripper
reports position, motor current and an object-detection status; the
simulation provides the position only. The signals an object-status
emulation would have to rely on (the controller's reached_goal and stalled
results) are characterised, including their ambiguity. Findings are recorded
in docs/simulation/robotiq-2f85.md.
"""

import itertools
import math
from pathlib import Path
import statistics
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListHardwareInterfaces
from grasping_simulation.ros_testing import (
    call_service,
    GripperCommandOutcome,
    JointStateMonitor,
    send_gripper_command,
    spin_until,
    wait_for_active_controllers,
)
import launch
import launch.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
JOINTS = ['left_driver_joint']


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={'system': 'robotiq_2f85'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestRobotiqFeedback(unittest.TestCase):
    """Which feedback signals the simulated Robotiq 2F-85 provides."""

    node: Node
    joints: JointStateMonitor
    gripper: ActionClient

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_robotiq_feedback')
        cls.joints = JointStateMonitor(cls.node)
        cls.gripper = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper_controller/gripper_cmd'
        )
        wait_for_active_controllers(
            cls.node, {'joint_state_broadcaster', 'gripper_controller'}, timeout=60.0
        )

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def test_0_controller_spawner_finished(
        self, proc_info: launch_testing.ActiveProcInfoHandler
    ) -> None:
        proc_info.assertWaitForShutdown(process='spawner', timeout=60)

    def test_hardware_exports_no_current_or_object_status(self) -> None:
        client = self.node.create_client(
            ListHardwareInterfaces, '/controller_manager/list_hardware_interfaces'
        )
        response = call_service(self.node, client, ListHardwareInterfaces.Request(), 10.0)
        assert isinstance(response, ListHardwareInterfaces.Response)
        state = sorted(interface.name for interface in response.state_interfaces)
        command = sorted(interface.name for interface in response.command_interfaces)
        self.assertEqual(state, ['left_driver_joint/position', 'left_driver_joint/velocity'])
        self.assertEqual(command, ['left_driver_joint/position'])

    def test_joint_states_carry_measured_positions_only(self) -> None:
        messages: list[JointState] = []
        self.node.create_subscription(JointState, '/joint_states', messages.append, 200)
        self.assertTrue(spin_until(self.node, lambda: len(messages) >= 50, 15.0))
        for message in messages:
            self.assertEqual(list(message.name), JOINTS)
            self.assertTrue(all(math.isfinite(p) for p in message.position))
            self.assertTrue(all(math.isnan(v) for v in message.velocity))
            self.assertTrue(all(math.isnan(e) for e in message.effort))
        stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in messages]
        intervals = [b - a for a, b in itertools.pairwise(stamps)]
        self.assertAlmostEqual(statistics.median(intervals), 0.01, delta=0.002)

    def test_dynamic_joint_states_carry_position_only(self) -> None:
        received: list[DynamicJointState] = []
        self.node.create_subscription(
            DynamicJointState, '/dynamic_joint_states', received.append, 10
        )
        self.assertTrue(spin_until(self.node, lambda: bool(received), 15.0))
        message = received[-1]
        self.assertEqual(sorted(message.joint_names), JOINTS)
        for values in message.interface_values:
            self.assertEqual(list(values.interface_names), ['position'])

    def test_gripper_action_publishes_no_feedback(self) -> None:
        feedback: list[object] = []
        ready = self.gripper.wait_for_server(timeout_sec=10.0)  # type: ignore[no-untyped-call]
        self.assertTrue(ready)
        for target in (0.5, 0.0):
            goal = ParallelGripperCommand.Goal(command=JointState(position=[target]))
            future = self.gripper.send_goal_async(  # type: ignore[no-untyped-call]
                goal, feedback_callback=feedback.append
            )
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            result = future.result().get_result_async()
            rclpy.spin_until_future_complete(self.node, result, timeout_sec=20.0)
            self.assertTrue(result.done())
        self.assertEqual(feedback, [])

    def test_simulator_only_topics_are_isolated(self) -> None:
        # The only additional state topic is the simulator diagnostic of
        # actuator states and forces (ground truth, not a motor current),
        # remapped to the evaluator namespace. Without a grasp object there
        # is no object pose. No current, temperature or object-status topic.
        spin_until(self.node, lambda: False, 1.0)
        topics = {name for name, _ in self.node.get_topic_names_and_types()}
        self.assertIn('/evaluator/mujoco_actuators_states', topics)
        self.assertNotIn('/mujoco_actuators_states', topics)
        self.assertNotIn('/evaluator/object_odometry', topics)
        for word in ('current', 'temperature', 'grasp', 'object'):
            self.assertFalse([t for t in topics if word in t], word)

    def _goal(self, target: float) -> GripperCommandOutcome:
        return send_gripper_command(self.node, self.gripper, target, 20.0)

    def test_signals_for_object_status_emulation_are_ambiguous(self) -> None:
        # Real gOBJ: 0 moving, 1 stopped while opening, 2 stopped while
        # closing (object detected), 3 at the requested position. The
        # simulation offers only the action result once a goal ends:
        # reached_goal ~ 3, stalled while closing ~ 2. That mapping is
        # available only after stall_timeout (1 s), not while moving, and
        # it is ambiguous: closing fully with no object also stalls, because
        # the pads meet (0.781 rad) before the 0.8 rad goal.
        self.assertTrue(self._goal(0.0).reached_goal)
        free = self._goal(0.6)
        self.assertTrue(free.reached_goal)
        self.assertFalse(free.stalled)
        empty_full_close = self._goal(0.8)
        self.assertTrue(empty_full_close.stalled)
        self.assertFalse(empty_full_close.reached_goal)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

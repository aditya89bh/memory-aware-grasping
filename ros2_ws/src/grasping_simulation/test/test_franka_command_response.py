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
Command response of the simulated Franka hand through ROS 2.

Position goals across the stroke, response timing in simulation time, the
effect of goal speed and effort (none: the simulated hardware has no such
inputs), out-of-range and malformed goals, and preemption. Findings are
recorded in docs/simulation/franka-hand.md.
"""

from functools import partial
from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_simulation.ros_testing import (
    GripperCommandOutcome,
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
GRIPPER_ACTION = '/gripper_controller/gripper_cmd'
GOAL_TIMEOUT = 20.0
STROKE = 0.04  # m per finger
TOLERANCE = 0.002  # controller goal_tolerance


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={'system': 'franka_hand'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestFrankaCommandResponse(unittest.TestCase):
    """Response of the simulated Franka hand to ParallelGripperCommand goals."""

    node: Node
    gripper: ActionClient
    samples: list[tuple[float, float, float]]  # (stamp, finger_joint1, finger_joint2)

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_franka_command_response')
        cls.gripper = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, GRIPPER_ACTION
        )
        cls.samples = []
        cls.node.create_subscription(JointState, '/joint_states', cls._on_joint_state, 500)
        wait_for_active_controllers(
            cls.node, {'joint_state_broadcaster', 'gripper_controller'}, timeout=60.0
        )

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    @classmethod
    def _on_joint_state(cls, message: JointState) -> None:
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        cls.samples.append((stamp, float(message.position[0]), float(message.position[1])))

    def test_0_controller_spawner_finished(
        self, proc_info: launch_testing.ActiveProcInfoHandler
    ) -> None:
        proc_info.assertWaitForShutdown(process='spawner', timeout=60)

    def _command(self, position: float, **kwargs: float) -> GripperCommandOutcome:
        return send_gripper_command(self.node, self.gripper, position, GOAL_TIMEOUT, **kwargs)

    def _time_to_reach(self, start: float, target: float, **kwargs: float) -> float:
        """
        Move to ``start``, then command ``target``; return seconds to tolerance.

        Measured in simulation time from motion onset (first joint state that
        left ``start``) to the first joint state within the goal tolerance,
        which excludes the latency between sending the goal and the
        controller's first update.
        """
        self.assertTrue(self._command(start).reached_goal)
        self.assertTrue(spin_until(self.node, partial(self._at_rest_near, start), 10.0))
        first_sample = len(self.samples)
        outcome = self._command(target, **kwargs)
        self.assertTrue(outcome.reached_goal, outcome)
        samples = self.samples[first_sample:]
        onset = next(stamp for stamp, finger, _ in samples if abs(finger - start) > 1e-4)
        reached = next(stamp for stamp, finger, _ in samples if abs(finger - target) < TOLERANCE)
        self.assertGreater(reached, onset, f'samples: {samples[:40]}')
        return reached - onset

    def _at_rest_near(self, position: float) -> bool:
        """Last ten joint states within 1e-5 m of ``position``."""
        recent = self.samples[-10:]
        return len(recent) == 10 and all(abs(f - position) < 1e-5 for _, f, _ in recent)

    def test_position_goals_across_stroke(self) -> None:
        for target in (STROKE, 0.0, 0.01, 0.03, 0.02, 0.005, 0.035):
            outcome = self._command(target)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, target)
            self.assertTrue(outcome.reached_goal, target)
            self.assertFalse(outcome.stalled, target)
            # Settled position: the servo has no steady-state error in free motion.
            spin_until(self.node, lambda: False, 1.0)
            _, finger1, finger2 = self.samples[-1]
            self.assertAlmostEqual(finger1, target, delta=1e-4)
            self.assertAlmostEqual(finger2, target, delta=1e-4)

    def test_full_stroke_response_time(self) -> None:
        # Python model characterisation: 99 % of the stroke in 0.468 s; the
        # 2 mm tolerance is 95 % of the stroke.
        closing = self._time_to_reach(STROKE, 0.0)
        opening = self._time_to_reach(0.0, STROKE)
        self.assertGreater(closing, 0.2)
        self.assertLess(closing, 0.45)
        self.assertGreater(opening, 0.2)
        self.assertLess(opening, 0.45)

    def test_goal_speed_and_effort_have_no_effect(self) -> None:
        slow_weak = self._time_to_reach(STROKE, 0.0, velocity=0.005, effort=1.0)
        fast_strong = self._time_to_reach(STROKE, 0.0, velocity=0.2, effort=100.0)
        default = self._time_to_reach(STROKE, 0.0)
        # Equal within the joint-state sampling period (10 ms) plus one cycle.
        self.assertAlmostEqual(slow_weak, fast_strong, delta=0.021)
        self.assertAlmostEqual(slow_weak, default, delta=0.021)

    def test_out_of_range_goals_stall_at_the_limit(self) -> None:
        # The controller forwards the goal unchanged; MuJoCo clamps ctrl to the
        # actuator range, the fingers stop at the limit and the controller
        # reports a stall after stall_timeout.
        for goal, limit in ((0.06, STROKE), (-0.01, 0.0)):
            outcome = self._command(goal)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, goal)
            self.assertTrue(outcome.stalled, goal)
            self.assertFalse(outcome.reached_goal, goal)
            assert outcome.position is not None
            self.assertAlmostEqual(outcome.position, limit, delta=1e-3)

    def test_goal_with_wrong_number_of_positions_is_rejected(self) -> None:
        self.assertFalse(
            send_gripper_command(self.node, self.gripper, [0.01, 0.02], GOAL_TIMEOUT).accepted
        )
        self.assertFalse(send_gripper_command(self.node, self.gripper, [], GOAL_TIMEOUT).accepted)

    def test_new_goal_preempts_active_goal(self) -> None:
        self.assertTrue(self._command(STROKE).reached_goal)
        first = self.gripper.send_goal_async(  # type: ignore[no-untyped-call]
            ParallelGripperCommand.Goal(command=JointState(position=[0.0]))
        )
        rclpy.spin_until_future_complete(self.node, first, timeout_sec=5.0)
        first_handle = first.result()
        self.assertTrue(first_handle.accepted)
        spin_until(self.node, lambda: False, 0.05)
        second = self._command(0.03)
        self.assertTrue(second.reached_goal)
        first_result = first_handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, first_result, timeout_sec=5.0)
        self.assertEqual(first_result.result().status, GoalStatus.STATUS_CANCELED)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

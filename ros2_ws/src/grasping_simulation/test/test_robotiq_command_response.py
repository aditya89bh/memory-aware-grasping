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
Command response of the simulated Robotiq 2F-85 through ROS 2.

Position (driver angle) goals across the range, response timing in
simulation time, the effect of goal speed and effort (none: the simulated
hardware has no such inputs; on the real gripper effort is a current
threshold, never a measured contact force), out-of-range and malformed goals,
and preemption. Findings are recorded in docs/simulation/robotiq-2f85.md.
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
OPEN = 0.0  # rad
CLOSED_FREE = 0.75  # rad; largest goal reachable without the pads touching
PADS_MEET = 0.781  # rad
TOLERANCE = 0.01  # controller goal_tolerance (rad)
SPRING_OFFSET = 0.005  # rad; upper bound of the steady-state offset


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


class TestRobotiqCommandResponse(unittest.TestCase):
    """Response of the simulated Robotiq 2F-85 to ParallelGripperCommand goals."""

    node: Node
    gripper: ActionClient
    samples: list[tuple[float, float]]  # (stamp, left_driver_joint)

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_robotiq_command_response')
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
        cls.samples.append((stamp, float(message.position[0])))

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
        onset = next(stamp for stamp, driver in samples if abs(driver - start) > 1e-3)
        reached = next(stamp for stamp, driver in samples if abs(driver - target) < TOLERANCE)
        self.assertGreater(reached, onset, f'samples: {samples[:40]}')
        return reached - onset

    def _at_rest_near(self, position: float) -> bool:
        """Last ten joint states unchanged and within the spring offset of ``position``."""
        recent = [driver for _, driver in self.samples[-10:]]
        return (
            len(recent) == 10
            and max(recent) - min(recent) < 1e-6
            and -1e-3 < recent[-1] - position < SPRING_OFFSET
        )

    def test_position_goals_across_range(self) -> None:
        for target in (CLOSED_FREE, OPEN, 0.1, 0.3, 0.5, 0.65, 0.2):
            outcome = self._command(target)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, target)
            self.assertTrue(outcome.reached_goal, target)
            self.assertFalse(outcome.stalled, target)
            self.assertTrue(spin_until(self.node, partial(self._at_rest_near, target), 10.0))

    def test_full_range_response_time(self) -> None:
        # The tendon force saturates at its +-5 limit for most of the motion.
        closing = self._time_to_reach(OPEN, CLOSED_FREE)
        opening = self._time_to_reach(CLOSED_FREE, OPEN)
        # Measured: closing 0.430-0.432 s, opening 0.480-0.484 s.
        self.assertGreater(closing, 0.3)
        self.assertLess(closing, 0.55)
        self.assertGreater(opening, 0.35)
        self.assertLess(opening, 0.6)

    def test_goal_speed_and_effort_have_no_effect(self) -> None:
        slow_weak = self._time_to_reach(OPEN, CLOSED_FREE, velocity=0.01, effort=0.0)
        fast_strong = self._time_to_reach(OPEN, CLOSED_FREE, velocity=10.0, effort=255.0)
        default = self._time_to_reach(OPEN, CLOSED_FREE)
        # Equal within the joint-state sampling period (10 ms) plus one cycle.
        self.assertAlmostEqual(slow_weak, fast_strong, delta=0.021)
        self.assertAlmostEqual(slow_weak, default, delta=0.021)

    def test_out_of_range_goals_stall(self) -> None:
        # The controller forwards the goal unchanged. Beyond 0.8 rad MuJoCo
        # clamps the actuator, and the pads meet before that; below 0 the
        # driver stops at its limit plus the spring offset. Both stall.
        for goal, stop in ((1.0, PADS_MEET), (-0.1, 0.0)):
            outcome = self._command(goal)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, goal)
            self.assertTrue(outcome.stalled, goal)
            self.assertFalse(outcome.reached_goal, goal)
            assert outcome.position is not None
            self.assertAlmostEqual(outcome.position, stop, delta=SPRING_OFFSET + 0.005)

    def test_goal_with_wrong_number_of_positions_is_rejected(self) -> None:
        self.assertFalse(
            send_gripper_command(self.node, self.gripper, [0.01, 0.02], GOAL_TIMEOUT).accepted
        )
        self.assertFalse(send_gripper_command(self.node, self.gripper, [], GOAL_TIMEOUT).accepted)

    def test_new_goal_preempts_active_goal(self) -> None:
        self.assertTrue(self._command(OPEN).reached_goal)
        first = self.gripper.send_goal_async(  # type: ignore[no-untyped-call]
            ParallelGripperCommand.Goal(command=JointState(position=[CLOSED_FREE]))
        )
        rclpy.spin_until_future_complete(self.node, first, timeout_sec=5.0)
        first_handle = first.result()
        self.assertTrue(first_handle.accepted)
        spin_until(self.node, lambda: False, 0.05)
        second = self._command(0.2)
        self.assertTrue(second.reached_goal)
        first_result = first_handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, first_result, timeout_sec=5.0)
        self.assertEqual(first_result.result().status, GoalStatus.STATUS_CANCELED)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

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
Invalid and boundary commands through the gateway, on both simulated grippers.

For each gripper with its default actuation, and for the Robotiq with the
servo (launch parametrised by ``system`` and ``actuation``), every invalid goal in
REJECTED is refused with the expected error code, the reason is published on
``/gripper/command_rejections``, and the actuated joint does not move. Goals
exactly at the configured limits are accepted and executed. Limits come from
the installed config/grippers.yaml.
"""

from dataclasses import dataclass, field, replace
from functools import partial
import json
import math
from pathlib import Path
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.limits import GripperLimits, load_limits
from grasping_control.ros_testing import wait_at_rest, wait_for_gateway_ready
from grasping_simulation.ros_testing import (
    JointStateMonitor,
    spin_until,
    wait_for_active_controllers,
)
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 20.0
# Largest joint displacement counted as "did not move" (m or rad).
STILL = {'franka_hand': 1e-4, 'robotiq_2f85': 1e-3}
WATCH = 1.0  # s of joint states observed after each rejection
EPSILON = 1e-6  # native units beyond a bound
# (system, actuation) launched: each gripper with its default (force_pid,
# trajectory backend), and the Robotiq with the servo (parallel_gripper
# backend), which gripper_control.launch.py still supports.
CONFIGURATIONS = [
    ('franka_hand', 'force_pid'),
    ('robotiq_2f85', 'force_pid'),
    ('robotiq_2f85', 'servo'),
]


@dataclass(frozen=True)
class Goal:
    """A raw ParallelGripperCommand goal; values may be invalid on purpose."""

    position: list[float]
    velocity: list[float] = field(default_factory=list)
    effort: list[float] = field(default_factory=list)
    name: list[str] = field(default_factory=list)


def rejected_goals(limits: GripperLimits) -> list[tuple[str, Goal, str]]:
    """Return (label, goal, expected error code) for every invalid case."""
    low, high = limits.position.low, limits.position.high
    middle = (low + high) / 2
    return [
        ('nan position', Goal([math.nan]), 'not_finite'),
        ('+inf position', Goal([math.inf]), 'not_finite'),
        ('-inf position', Goal([-math.inf]), 'not_finite'),
        ('nan velocity', Goal([middle], velocity=[math.nan]), 'not_finite'),
        ('inf effort', Goal([middle], effort=[math.inf]), 'not_finite'),
        ('just above max', Goal([high + EPSILON]), 'out_of_range'),
        ('just below min', Goal([low - EPSILON]), 'out_of_range'),
        ('far out of range', Goal([1e6]), 'out_of_range'),
        ('missing position', Goal([]), 'missing'),
        ('two positions', Goal([middle, middle]), 'wrong_dimension'),
        ('two velocities', Goal([middle], velocity=[0.1, 0.1]), 'wrong_dimension'),
        *optional_input_cases(limits, middle),
        ('unknown joint', Goal([middle], name=['not_a_joint']), 'unknown_joint'),
        ('two joint names', Goal([middle], name=[limits.joint, limits.joint]), 'unknown_joint'),
    ]


def with_input(name: str, middle: float, value: float) -> Goal:
    """Return a goal at ``middle`` with ``value`` as its speed or effort."""
    if name == 'velocity':
        return Goal([middle], velocity=[value])
    return Goal([middle], effort=[value])


def optional_input_cases(limits: GripperLimits, middle: float) -> list[tuple[str, Goal, str]]:
    """Speed and effort: unsupported, or outside their range if supported."""
    cases = []
    for name, allowed in (('velocity', limits.speed), ('effort', limits.effort)):
        if allowed is None:
            cases.append((f'unsupported {name}', with_input(name, middle, 1.0), 'unsupported'))
            continue
        for label, value in (
            ('just above max', allowed.high * (1 + EPSILON)),
            ('just below min', allowed.low * (1 - EPSILON)),
            ('zero', 0.0),
            ('negative', -allowed.default if allowed.default else -1.0),
        ):
            cases.append((f'{name} {label}', with_input(name, middle, value), 'out_of_range'))
    return cases


def effective_limits(system: str, actuation: str) -> GripperLimits:
    """Limits the gateway applies: speed and effort only with actuation force_pid."""
    limits = load_limits()[system]
    if actuation == 'force_pid':
        return limits
    return replace(limits, speed=None, effort=None)


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system, actuation', CONFIGURATIONS
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str, actuation: str) -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'),
                launch_arguments={'system': system, 'actuation': actuation}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestCommandRejection(unittest.TestCase):
    """Invalid goals never reach the actuator; boundary goals are executed."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    rejections: list[dict[str, list[dict[str, str]]]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_command_rejection')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.rejections = []
        cls.node.create_subscription(String, '/gripper/command_rejections', cls._on_rejection, 50)
        wait_for_active_controllers(
            cls.node, {'joint_state_broadcaster', 'gripper_controller'}, timeout=60.0
        )
        assert cls.gateway.wait_for_server(timeout_sec=30.0)  # type: ignore[no-untyped-call]
        wait_for_gateway_ready(cls.node, timeout=30.0)

    @classmethod
    def _on_rejection(cls, message: String) -> None:
        cls.rejections.append(json.loads(message.data))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _send(self, goal: Goal) -> tuple[bool, int | None]:
        """Send ``goal``; return (accepted, terminal status or None)."""
        # Validation precedes readiness, so invalid goals are still rejected
        # for their errors; valid goals must not meet a transient not-ready.
        wait_for_gateway_ready(self.node, timeout=10.0)
        message = ParallelGripperCommand.Goal(
            command=JointState(
                name=goal.name, position=goal.position, velocity=goal.velocity, effort=goal.effort
            )
        )
        future = self.gateway.send_goal_async(message)  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=GOAL_TIMEOUT)
        handle = future.result()
        if not handle.accepted:
            return False, None
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=GOAL_TIMEOUT)
        self.assertTrue(result.done(), 'goal did not finish')
        return True, int(result.result().status)

    def _rejected_after(self, count: int) -> bool:
        return len(self.rejections) > count

    def _position(self, joint: str) -> float:
        position = self.joints.position(joint)
        assert position is not None
        return position

    def _watch(self, joint: str, seconds: float) -> list[float]:
        positions = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            positions.append(self._position(joint))
        return positions

    def test_invalid_goals_are_rejected_without_motion(self, system: str, actuation: str) -> None:
        limits = effective_limits(system, actuation)
        middle = (limits.position.low + limits.position.high) / 2
        accepted, status = self._send(Goal([middle]))
        self.assertEqual((accepted, status), (True, GoalStatus.STATUS_SUCCEEDED))
        for label, goal, code in rejected_goals(limits):
            with self.subTest(label):
                before = wait_at_rest(self.node, self.joints, limits.joint, STILL[system] / 2)
                count = len(self.rejections)
                accepted, _ = self._send(goal)
                self.assertFalse(accepted)
                self.assertTrue(spin_until(self.node, partial(self._rejected_after, count), 5.0))
                codes = [error['code'] for error in self.rejections[-1]['errors']]
                self.assertIn(code, codes)
                moved = max(abs(p - before) for p in self._watch(limits.joint, WATCH))
                self.assertLess(moved, STILL[system])

    def test_goals_at_the_limits_are_executed(self, system: str, actuation: str) -> None:
        limits = effective_limits(system, actuation)
        joint = limits.joint
        for target in (limits.position.low, limits.position.high, limits.position.low):
            with self.subTest(target=target):
                accepted, status = self._send(Goal([target], name=[joint]))
                self.assertEqual((accepted, status), (True, GoalStatus.STATUS_SUCCEEDED))
                self._watch(joint, 0.3)
                # The Robotiq pads meet at about 0.781 rad, before the 0.8 rad
                # limit (docs/simulation/robotiq-2f85.md).
                tolerance = 0.03 if system == 'robotiq_2f85' else 1e-3
                self.assertAlmostEqual(self._position(joint), target, delta=tolerance)

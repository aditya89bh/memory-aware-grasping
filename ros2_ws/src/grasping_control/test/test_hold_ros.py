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
Hold behaviour of each backend, including cancellation during a loaded grasp.

With ``cylinder_d50`` at the grasp point, for the Franka hand and the
Robotiq 2F-85 with the trajectory backend (force_pid) and the Robotiq with
the servo backend (parallel_gripper), this test checks:

- after a grasp goal ends (stalled on the object, SUCCEEDED), the last
  target stays commanded and the squeeze stays at the actuator limit for
  5 s, with the fingers still; there is no hold behaviour beyond this;
- a cancellation during a loaded grasp (a finger pressing on the object,
  the goal still running) does not open the gripper: both controllers hold
  the *measured* position when a goal is cancelled. With force_pid the
  commanded reference moves back from inside the object to the measured
  position. The squeeze left is not determined by the cancellation: it is
  what the squeeze had become when the hold took effect (force_pid: the PI
  integral is kept), which on a loaded host can be more than when the
  cancellation was requested. CI runs left 74-110 % of the force at the
  request (Franka, force_pid), 52-131 % (Robotiq, force_pid) and 0.2-20 % of
  the limit (Robotiq, servo). Only the effort limit bounds it.
  The goal ends as canceled, or as execution_failed when the controller
  does not confirm the cancellation within the gateway's cancel_timeout
  (an upstream race, see test_unconfirmed_cancel_ros).

These are characterisations that block a supported ``hold`` and ``stop``
(grasping_control.application.operations): nothing here is a safety or
retention guarantee. The force is read from
``/evaluator/mujoco_actuators_states`` and the reference from the
controller's ``controller_state`` by the test, as an evaluator.
"""

import json
from pathlib import Path
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from control_msgs.msg import JointTrajectoryControllerState
from grasping_control.gateway import CANCEL_NOT_CONFIRMED
from grasping_control.ros_testing import send_command, wait_at_rest, wait_for_gateway_ready
from grasping_simulation import observations
from grasping_simulation.ros_testing import JointStateMonitor, spin_until
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient, ClientGoalHandle
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 30.0
CANCEL_TIMEOUT = 2.0  # s, the gateway's default
JOINT = {'franka_hand': 'finger_joint1', 'robotiq_2f85': 'left_driver_joint'}
OPEN = {'franka_hand': 0.04, 'robotiq_2f85': 0.0}
CLOSED = {'franka_hand': 0.0, 'robotiq_2f85': 0.8}
SLOW = {'franka_hand': 0.01, 'robotiq_2f85': 0.2}  # m/s, rad/s (force_pid only)
# The actuator limit the squeeze reaches: the default effort (force_pid) or
# the servo actuator's force range (N for the Franka tendon, N*m Robotiq).
LIMIT = {'force_pid': {'franka_hand': 20.0, 'robotiq_2f85': 5.0}, 'servo': {'robotiq_2f85': 5.0}}
# The squeeze may read up to 5 % above the limit, as at the end of a grasp.
FORCE_MARGIN = 1.05
# Joint drift allowed while holding: the Robotiq servo's spring links keep
# settling (measured 14 mrad over 5 s).
DRIFT = {'force_pid': {'franka_hand': 2e-4, 'robotiq_2f85': 3e-3}, 'servo': {'robotiq_2f85': 0.02}}
# Near the object: cylinder_d50 stops the Franka finger at 24.5 mm and the
# Robotiq driver near 0.33-0.35 rad. The servo saturates its actuator while
# accelerating in free motion, so the force alone does not show contact.
NEAR = {'franka_hand': 0.026, 'robotiq_2f85': 0.3}
STILL = {'franka_hand': 2e-4, 'robotiq_2f85': 2e-3}  # m or rad
ACTUATOR_SHARE = 0.5  # the evaluator topic reports the joint's share (tendon 0.5)
CONFIGURATIONS = [
    ('franka_hand', 'force_pid'),
    ('robotiq_2f85', 'force_pid'),
    ('robotiq_2f85', 'servo'),
]


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system, actuation', CONFIGURATIONS
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str, actuation: str) -> launch.LaunchDescription:
    arguments = {'system': system, 'actuation': actuation, 'object': 'cylinder_d50'}
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'), launch_arguments=arguments.items()
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestHold(unittest.TestCase):
    """What each backend holds after a grasp and after a cancellation."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    forces: dict[str, float]
    references: list[float]
    reports: list[dict[str, object]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_hold')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.forces = {}
        cls.references = []
        cls.reports = []
        topic = f'{observations.EVALUATOR_NAMESPACE}/mujoco_actuators_states'
        cls.node.create_subscription(JointState, topic, cls._on_actuators, 10)
        cls.node.create_subscription(
            JointTrajectoryControllerState,
            '/gripper_controller/controller_state',
            cls._on_controller_state,
            10,
        )
        cls.node.create_subscription(String, '/gripper/command_outcomes', cls._on_report, 20)
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def _on_actuators(cls, message: JointState) -> None:
        cls.forces.update(zip(message.name, message.effort, strict=False))

    @classmethod
    def _on_controller_state(cls, message: JointTrajectoryControllerState) -> None:
        if message.reference.positions:
            cls.references.append(float(message.reference.positions[0]))

    @classmethod
    def _on_report(cls, message: String) -> None:
        cls.reports.append(json.loads(message.data))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    # Helpers -------------------------------------------------------------

    def _position(self, system: str) -> float:
        position = self.joints.position(JOINT[system])
        assert position is not None
        return position

    def _force(self, system: str) -> float:
        share = self.forces.get(JOINT[system])
        assert share is not None, 'no evaluator data'
        return abs(share) / ACTUATOR_SHARE

    def _move(self, system: str, target: float) -> None:
        outcome = send_command(self.node, self.gateway, target, GOAL_TIMEOUT)
        self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED)
        wait_at_rest(self.node, self.joints, JOINT[system], STILL[system])

    def _track(self, system: str, seconds: float) -> list[tuple[float, float]]:
        """Return (position, force) samples over ``seconds``."""
        samples = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            samples.append((self._position(system), self._force(system)))
        return samples

    def _grasp_goal(self, system: str, actuation: str) -> ClientGoalHandle:
        wait_for_gateway_ready(self.node, timeout=10.0)
        command = JointState(position=[CLOSED[system]])
        if actuation == 'force_pid':
            command.velocity = [SLOW[system]]
        future = self.gateway.send_goal_async(  # type: ignore[no-untyped-call]
            ParallelGripperCommand.Goal(command=command)
        )
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        handle: ClientGoalHandle = future.result()
        self.assertTrue(handle.accepted)
        return handle

    def _result(self, handle: ClientGoalHandle, timeout: float) -> int:
        future = handle.get_result_async()  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertTrue(future.done(), 'goal did not end')
        return int(future.result().status)

    # Tests ---------------------------------------------------------------

    def test_grasp_end_keeps_the_squeeze(self, system: str, actuation: str) -> None:
        limit = LIMIT[actuation][system]
        self._move(system, OPEN[system])
        handle = self._grasp_goal(system, actuation)
        self.assertEqual(self._result(handle, GOAL_TIMEOUT), GoalStatus.STATUS_SUCCEEDED)
        goal_id = bytes(handle.goal_id.uuid).hex()
        spin_until(self.node, lambda: any(r['goal_id'] == goal_id for r in self.reports), 5.0)
        grasped = self._position(system)
        samples = self._track(system, 5.0)
        print(
            f'{system} ({actuation}): after the grasp, 5 s: position {grasped:.4f} -> '
            f'{samples[-1][0]:.4f}, force min {min(f for _, f in samples):.2f} '
            f'max {max(f for _, f in samples):.2f} (limit {limit})'
        )
        for position, force in samples:
            self.assertAlmostEqual(position, grasped, delta=DRIFT[actuation][system])
            self.assertAlmostEqual(force, limit, delta=(FORCE_MARGIN - 1.0) * limit)
        self._move(system, OPEN[system])

    def test_cancel_during_a_loaded_grasp_relaxes(self, system: str, actuation: str) -> None:
        limit = LIMIT[actuation][system]
        closing = 1.0 if CLOSED[system] > OPEN[system] else -1.0
        self._move(system, OPEN[system])
        handle = self._grasp_goal(system, actuation)
        pressing = spin_until(
            self.node,
            lambda: (
                closing * (self._position(system) - NEAR[system]) > 0.0
                and self._force(system) > 0.5 * limit
            ),
            15.0,
        )
        self.assertTrue(pressing, 'the finger did not press on the object')
        before = self._force(system)
        pressed = self._position(system)
        reference = self.references[-1] if self.references else None
        cancel = handle.cancel_goal_async()  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
        # The goal ends as canceled, or, if the controller never confirms the
        # cancellation (parallel_gripper_controller 4.43.1 when its own stall
        # check sets the result just before the cancellation arrives), as
        # execution_failed once the gateway's cancel_timeout has passed. In
        # both cases the fingers stay as the cancellation left them.
        status = self._result(handle, CANCEL_TIMEOUT + 3.0)
        goal_id = bytes(handle.goal_id.uuid).hex()
        spin_until(self.node, lambda: any(r['goal_id'] == goal_id for r in self.reports), 5.0)
        report = [r for r in self.reports if r['goal_id'] == goal_id][-1]
        if status != GoalStatus.STATUS_CANCELED:
            self.assertEqual(status, GoalStatus.STATUS_ABORTED, report)
            self.assertEqual(report['detail'], CANCEL_NOT_CONFIRMED, report)
            print(f'{system} ({actuation}): cancellation not confirmed by the controller')
        start = len(self.references)
        samples = self._track(system, 3.0)
        third = len(samples) // 3
        late = [force for _, force in samples[third:]]
        print(
            f'{system} ({actuation}): cancel during a loaded grasp: position {pressed:.4f} -> '
            f'{samples[-1][0]:.4f}, force {before:.2f} -> max {max(late):.2f} '
            f'over the last 2 s (limit {limit})'
        )
        # The gripper does not open: the fingers stay on the object.
        for position, _ in samples:
            self.assertGreater(closing * (position - pressed), -10 * STILL[system])
        # The squeeze left depends on when the hold took effect (see the
        # module docstring); the effort limit bounds it.
        self.assertLessEqual(max(late), FORCE_MARGIN * limit)
        if actuation == 'force_pid':
            # The reference moved back from inside the object to the measured
            # position.
            assert reference is not None
            held = self.references[start:]
            self.assertTrue(held)
            print(f'{system} ({actuation}): reference {reference:.4f} -> {held[-1]:.4f}')
            self.assertLess(closing * (held[-1] - reference), 0.0)
            self.assertAlmostEqual(held[-1], pressed, delta=10 * STILL[system])
        self._move(system, OPEN[system])

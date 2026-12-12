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
Effort adjustment through the gateway, without a new trajectory (04B C07).

Each gripper closes on ``cylinder_d50`` at the frozen grasp effort; once the
fingers rest on the object, the test asks ``/gripper/adjust_effort`` for a
higher limit for the executing goal. As evaluator it reads the actuator
force (``/evaluator/mujoco_actuators_states``, the joint's half share):

- the force rises to the new limit and never falls below the old one (a
  new goal would restart the reference and dip it: 04A, section E);
- the goal is not preempted or restarted: it ends ``succeeded`` (stalled)
  and its outcome lists the adjustment and the final limit;
- requests for another goal, outside the range or with no goal executing
  are refused, and change nothing; so are a reused adjustment id and a
  request that states a limit other than the applied one (C09).
"""

import json
import math
from pathlib import Path
import time
import unittest
import uuid

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.adjustment import (
    ADJUST_SERVICE,
    Code,
    EFFORT_UNITS,
    EffortAdjustmentRequest,
    EffortAdjustmentResult,
    Phase,
)
from grasping_control.limits import load_limits
from grasping_control.ros_testing import send_command, wait_for_gateway_ready
from grasping_interfaces.srv import AdjustEffort
from grasping_simulation.ros_testing import JointStateMonitor, spin_until
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.client import Client
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 30.0
OBJECT = 'cylinder_d50'
STROKE = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.8)}  # (open, closed)
# (grasp effort, adjusted effort), native units: N (Franka), N*m (Robotiq).
EFFORTS = {'franka_hand': (20.0, 40.0), 'robotiq_2f85': (2.5, 5.0)}
REST = {'franka_hand': 2e-5, 'robotiq_2f85': 1e-3}  # motion per 50 ms that is rest
JOINT_SHARE = 0.5  # the published actuator effort is half the actuator force
HOLD = 0.8  # s after the adjustment
FORCE_TIMEOUT = 3.0  # s for the grasp force to build up after the fingers rest
# Closing speed of the grasp (native units): slow enough that the trajectory
# is still executing (it ends about 1 s after its ramp) when the adjustment
# is sent; at the default speed the margin was about 0.5 s locally, which a
# busy CI runner exceeded. The adjustment is sent as soon as the grasp force
# has built up (at most FORCE_TIMEOUT after the fingers rested).
GRASP_SPEED = {'franka_hand': 0.02, 'robotiq_2f85': 0.2}


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system', ['franka_hand', 'robotiq_2f85']
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str) -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'),
                launch_arguments={'system': system, 'object': OBJECT}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestEffortAdjustment(unittest.TestCase):
    """Raise the effort limit of a grasp in progress."""

    node: Node
    gateway: ActionClient
    adjust: Client
    joints: JointStateMonitor
    forces: list[tuple[float, JointState]]
    outcomes: list[dict[str, object]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_effort_adjustment')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.adjust = cls.node.create_client(AdjustEffort, ADJUST_SERVICE)
        cls.joints = JointStateMonitor(cls.node)
        cls.forces = []
        cls.outcomes = []
        cls.node.create_subscription(
            JointState, '/evaluator/mujoco_actuators_states', cls._on_actuators, 10
        )
        cls.node.create_subscription(String, '/gripper/command_outcomes', cls._on_outcome, 10)
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def _on_actuators(cls, message: JointState) -> None:
        cls.forces.append((time.monotonic(), message))

    @classmethod
    def _on_outcome(cls, message: String) -> None:
        cls.outcomes.append(json.loads(message.data))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _force(self, message: object, joint: str) -> float:
        names = list(message.name)  # type: ignore[attr-defined]
        effort = message.effort[names.index(joint)]  # type: ignore[attr-defined]
        return abs(float(effort)) / JOINT_SHARE

    def _call(self, request: EffortAdjustmentRequest) -> EffortAdjustmentResult:
        self.assertTrue(self.adjust.wait_for_service(timeout_sec=10.0))
        future = self.adjust.call_async(request.to_message(AdjustEffort.Request()))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        answered = future.done()  # type: ignore[no-untyped-call]
        self.assertTrue(answered, 'no answer to the adjustment')
        response = future.result()  # type: ignore[no-untyped-call]
        return EffortAdjustmentResult.from_message(request.adjustment_id, response, request.unit)

    def _request(
        self, system: str, goal_id: str, effort: float, expected: float
    ) -> EffortAdjustmentRequest:
        return EffortAdjustmentRequest(
            uuid.uuid4().hex,
            goal_id,
            f'test-{system}-grasp',
            load_limits()[system].joint,
            EFFORT_UNITS[system],
            effort,
            expected,
            2.0,
        )

    def _wait_at_rest(self, joint: str, rest: float, timeout: float) -> None:
        window: list[float] = []
        moved = False
        start = self.joints.position(joint)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            spin_until(self.node, lambda: False, 0.05)
            position = self.joints.position(joint)
            assert position is not None and start is not None
            moved = moved or abs(position - start) > 50 * rest
            window = [*window, position][-3:]
            if moved and len(window) == 3 and max(window) - min(window) <= rest:
                return
        self.fail(f'{joint} did not come to rest on the object')

    def test_raising_the_limit_mid_grasp_keeps_the_trajectory(self, system: str) -> None:
        joint = load_limits()[system].joint
        opened, closed = STROKE[system]
        grasp, raised = EFFORTS[system]
        self.assertEqual(
            send_command(self.node, self.gateway, opened, GOAL_TIMEOUT).status,
            GoalStatus.STATUS_SUCCEEDED,
        )
        # The opening is retained now (the gateway does not know grasps from
        # openings; the application binds adjustments to its grasp).
        other = self._call(self._request(system, uuid.uuid4().hex, raised, grasp))
        self.assertIs(other.code, Code.NOT_OWNER)
        goal = ParallelGripperCommand.Goal()
        goal.command.position = [closed]
        goal.command.effort = [grasp]
        goal.command.velocity = [GRASP_SPEED[system]]
        sent = self.gateway.send_goal_async(goal)  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=10.0)
        handle = sent.result()
        self.assertTrue(handle.accepted)
        goal_id = bytes(handle.goal_id.uuid).hex()
        self._wait_at_rest(joint, REST[system], 10.0)
        # The grasp force builds up as the reference moves on past the object.
        spin_until(
            self.node,
            lambda: self._force(self.forces[-1][1], joint) > 0.95 * grasp,
            FORCE_TIMEOUT,
        )
        before = self._force(self.forces[-1][1], joint)

        refused = [
            self._call(self._request(system, uuid.uuid4().hex, raised, grasp)),
            self._call(self._request(system, goal_id, 1e3, grasp)),
        ]
        self.assertEqual([r.code for r in refused], [Code.NOT_OWNER, Code.OUT_OF_RANGE])

        mark = len(self.forces)
        request = self._request(system, goal_id, raised, grasp)
        result = self._call(request)
        self.assertIs(result.code, Code.APPLIED, result.message)
        self.assertEqual(result.phase, Phase.ACTIVE)  # mid grasp, not after it
        self.assertEqual((result.previous_effort, result.applied_effort), (grasp, raised))
        self.assertEqual(result.goal_id, goal_id)
        self.assertIn('not measured', result.message)
        spin_until(self.node, lambda: False, HOLD)
        after = [self._force(m, joint) for _, m in self.forces[mark:]]
        print(
            f'{system}: force {before:.3f} before; after the adjustment min {min(after):.3f}, '
            f'final {after[-1]:.3f} (limit {raised}); latency {result.latency_s:.4f} s'
        )
        self.assertGreater(before, 0.95 * grasp)
        self.assertGreater(min(after), 0.95 * grasp)  # no dip below the held force
        self.assertAlmostEqual(after[-1], raised, delta=0.05 * raised)
        self.assertLess(max(after), raised * 1.01)

        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, done, timeout_sec=GOAL_TIMEOUT)
        self.assertEqual(done.result().status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(done.result().result.stalled)
        reported = lambda: any(o['goal_id'] == goal_id for o in self.outcomes)  # noqa: E731
        self.assertTrue(spin_until(self.node, reported, 5.0))
        outcome = next(o for o in self.outcomes if o['goal_id'] == goal_id)
        self.assertEqual(outcome['outcome'], 'succeeded')
        self.assertEqual(outcome['adjustments'], [request.adjustment_id])
        final = outcome['final_effort']
        assert isinstance(final, float)
        self.assertTrue(math.isclose(final, raised))

        # Limits (C09): an id is used once, and the client must state the
        # applied limit; neither refusal changes anything.
        self.assertIs(self._call(request).code, Code.DUPLICATE)
        stale = self._call(self._request(system, goal_id, grasp, grasp))
        self.assertIs(stale.code, Code.STALE_EXPECTATION, stale.message)

        # Retained: the succeeded goal's target is still commanded, so its
        # limit can still be set, until another goal (here the release) starts.
        mark = len(self.forces)
        retained = self._call(self._request(system, goal_id, grasp, raised))
        self.assertIs(retained.code, Code.APPLIED, retained.message)
        self.assertEqual(retained.phase, Phase.RETAINED)
        spin_until(self.node, lambda: False, HOLD)
        lowered = [self._force(m, joint) for _, m in self.forces[mark:]]
        self.assertAlmostEqual(lowered[-1], grasp, delta=0.05 * grasp)
        self.assertEqual(
            send_command(self.node, self.gateway, opened, GOAL_TIMEOUT).status,
            GoalStatus.STATUS_SUCCEEDED,
        )
        released = self._call(self._request(system, goal_id, raised, grasp))
        self.assertIs(released.code, Code.NO_GRASP, released.message)

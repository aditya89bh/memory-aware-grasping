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
Effort adjustment while an external load acts on the grasped object (04B C11).

Each gripper grasps ``cylinder_d50`` through the gateway at the frozen grasp
effort; the evaluator removes the support and applies the reference load
(5 N down, 1 s) as a segmented load (grasping_simulation.ros_evaluation,
C10), so that the simulator's parameter services stay available. The
grasp goal has ended (stalled on the object) and its target is retained,
as at the end of a conventional trial; 0.3 s into the load the test raises
its effort limit through ``/gripper/adjust_effort`` (phase ``retained``).
A second trial applies the same load without the adjustment. As
evaluator it measures, from the actuator force and the joint states
(simulator ground truth, evaluator only):

- the adjustment latency (request to answer, wall time);
- overshoot: the largest force after the adjustment against the new limit;
- temporary force reduction: the smallest force after the request against
  the force just before it;
- unintended opening: finger motion towards open after the request;
- the object's displacement under the load, with and without adjustment.

The test asserts that the adjustment is applied under load within one load
segment plus the gateway's own time, not counting the simulator's parameter
call that the gateway reports separately, and within the request's deadline
in all, that the force neither dips below the
held force nor overshoots the new limit, and that the fingers do not open;
it reports the displacements (an adjustment is not expected to change the
retention label of every gripper: that is the adaptive experiments' job).
"""

import json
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
)
from grasping_control.limits import load_limits
from grasping_control.ros_testing import send_command, wait_for_gateway_ready
from grasping_interfaces.srv import AdjustEffort
from grasping_simulation import scenes
from grasping_simulation.ros_evaluation import RosEvaluator
from grasping_simulation.ros_testing import JointStateMonitor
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

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 30.0
OBJECT = 'cylinder_d50'
STROKE = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.8)}  # (open, closed)
EFFORTS = {'franka_hand': (20.0, 40.0), 'robotiq_2f85': (2.5, 5.0)}
OPENING = {'franka_hand': 0.0005, 'robotiq_2f85': 0.01}  # motion towards open, m / rad
LOAD = (0.0, 0.0, -5.0)  # N, the reference load
WINDOW = 1.0  # s
ADJUST_AFTER = 0.3  # s of simulation time into the load
SEGMENT = 0.05  # s
JOINT_SHARE = 0.5
LATENCY_LIMIT = SEGMENT + 0.25  # s, wall: one segment plus the gateway's own time
# The gateway sets the limit through the simulator's parameter service. That
# call is the simulator's time, not the gateway's: on a CPU-starved host (the
# CI runners) it took up to 0.44 s while the simulation kept to real time
# (05B C18). The gateway reports it (actuation_latency); the limit above
# applies to the rest of the round trip. The whole round trip must still end
# within the request's deadline, after which the client stops waiting.
DEADLINE = 2.0  # s, the request's deadline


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
                launch_arguments={
                    'system': system,
                    'object': OBJECT,
                    'evaluator_tools': 'true',
                }.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestAdjustmentUnderLoad(unittest.TestCase):
    """Raise the effort limit while the evaluator pulls on the object."""

    node: Node
    gateway: ActionClient
    adjust: Client
    joints: JointStateMonitor
    forces: list[tuple[float, float, JointState]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_adjustment_under_load')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.adjust = cls.node.create_client(AdjustEffort, ADJUST_SERVICE)
        cls.joints = JointStateMonitor(cls.node)
        cls.forces = []
        cls.node.create_subscription(
            JointState, '/evaluator/mujoco_actuators_states', cls._on_actuators, 100
        )
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def _on_actuators(cls, message: JointState) -> None:
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        cls.forces.append((time.monotonic(), stamp, message))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _value(self, message: JointState, joint: str, field: str) -> float:
        names = list(message.name)
        return float(getattr(message, field)[names.index(joint)])

    def _trial(self, system: str, adjust: bool) -> dict[str, float]:
        joint = load_limits()[system].joint
        opened, closed = STROKE[system]
        grasp, raised = EFFORTS[system]
        evaluator = RosEvaluator(self.node, scenes.pedestal_height(system, OBJECT))
        evaluator.wait_ready(30.0)
        self.assertEqual(
            send_command(self.node, self.gateway, opened, GOAL_TIMEOUT).status,
            GoalStatus.STATUS_SUCCEEDED,
        )
        evaluator.reset()
        evaluator.settle(0.5)
        goal = ParallelGripperCommand.Goal()
        goal.command.position = [closed]
        goal.command.effort = [grasp]
        sent = self.gateway.send_goal_async(goal)  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=10.0)
        handle = sent.result()
        self.assertTrue(handle.accepted)
        goal_id = bytes(handle.goal_id.uuid).hex()
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, done, timeout_sec=GOAL_TIMEOUT)
        self.assertEqual(done.result().status, GoalStatus.STATUS_SUCCEEDED)
        evaluator.settle(0.3)
        evaluator.remove_support()
        evaluator.settle(0.3)

        load, start = evaluator.start_load(LOAD, WINDOW, SEGMENT)
        evaluator.wait_until(start.stamp + ADJUST_AFTER, 10.0)
        mark = len(self.forces)
        before = self._value(self.forces[-1][2], joint, 'effort')
        held = self._value(self.forces[-1][2], joint, 'position')
        latency = gateway_latency = actuation_latency = sim_elapsed = float('nan')
        if adjust:
            request = EffortAdjustmentRequest(
                uuid.uuid4().hex,
                goal_id,
                f'test-{system}-load',
                joint,
                EFFORT_UNITS[system],
                raised,
                grasp,
                DEADLINE,
            )
            sent_at = time.monotonic()
            sim_at = self.forces[-1][1]
            future = self.adjust.call_async(request.to_message(AdjustEffort.Request()))
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            latency = time.monotonic() - sent_at
            sim_elapsed = self.forces[-1][1] - sim_at
            self.assertTrue(future.done())  # type: ignore[no-untyped-call]
            response = future.result()  # type: ignore[no-untyped-call]
            result = EffortAdjustmentResult.from_message(
                request.adjustment_id, response, request.unit
            )
            self.assertIs(result.code, Code.APPLIED, result.message)
            gateway_latency = float('nan') if result.latency_s is None else result.latency_s
            actuation_latency = (
                float('nan') if result.actuation_latency_s is None else result.actuation_latency_s
            )
        record = evaluator.wait_load(load)
        self.assertTrue(record.complete, record.error)
        displacement = evaluator.displacement(start, start.stamp + WINDOW)
        after = self.forces[mark:]
        forces = [abs(self._value(m, joint, 'effort')) / JOINT_SHARE for _, _, m in after]
        positions = [self._value(m, joint, 'position') for _, _, m in after]
        sign = 1.0 if opened > closed else -1.0  # towards open
        result_row = {
            'adjusted': float(adjust),
            'latency_s': latency,
            # The gateway's share (receipt to answer), of which the
            # simulator's parameter call, and the simulation time that passed
            # during the round trip.
            'gateway_latency_s': gateway_latency,
            'actuation_latency_s': actuation_latency,
            'sim_elapsed_s': sim_elapsed,
            'force_before': abs(before) / JOINT_SHARE,
            'force_min_after': min(forces),
            'force_max_after': max(forces),
            'force_final': forces[-1],
            'opening': max(sign * (p - held) for p in positions),
            'displacement_m': displacement,
            'load_segments': float(len(record.segments)),
            'load_max_gap_s': max(record.gaps_s, default=0.0),
        }
        send_command(self.node, self.gateway, opened, GOAL_TIMEOUT)
        evaluator.reset()
        return result_row

    def test_adjustment_under_load(self, system: str) -> None:
        raised = EFFORTS[system][1]
        rows = {'without': self._trial(system, False), 'with': self._trial(system, True)}
        print(f'{system}: ' + json.dumps(rows, indent=1))
        adjusted = rows['with']
        self.assertLess(adjusted['latency_s'], DEADLINE)
        self.assertLess(adjusted['latency_s'] - adjusted['actuation_latency_s'], LATENCY_LIMIT)
        self.assertGreater(adjusted['force_min_after'], 0.95 * adjusted['force_before'])
        self.assertLess(adjusted['force_max_after'], 1.05 * raised)
        self.assertAlmostEqual(adjusted['force_final'], raised, delta=0.05 * raised)
        for row in rows.values():
            self.assertLess(row['opening'], OPENING[system])
            self.assertLess(row['load_max_gap_s'], 0.02)

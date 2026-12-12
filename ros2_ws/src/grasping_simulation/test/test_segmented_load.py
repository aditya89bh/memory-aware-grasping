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
A segmented load matches the plugin's load without blocking the simulator (04B C10).

The ExternalWrenchPlugin sleeps in its service callback for a wrench's
whole duration, so a continuous load stalls the simulator node's other
services (its parameters among them: the gateway's effort adjustments).
``SegmentedLoad`` requests short consecutive wrenches from its own thread.
On both grippers (servo models, ``cylinder_d50``):

- during a continuous load, a parameter request to the simulator node is
  answered only when the load ends; during a segmented load, within about
  one segment, and the caller is never blocked;
- magnitude, direction and duration are preserved: on the resting object a
  lateral segmented load moves it as far as the continuous load (within
  ``AGREEMENT``) in the same direction, and the summed requested wrench
  time equals the window, with bounded gaps between segments;
- on a grasped object, with the support removed, the reference load (5 N
  down, 1 s) gives the same retention label both ways.
"""

from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_simulation import observations, scenes
from grasping_simulation.ros_evaluation import APPLY_WRENCH, RosEvaluator, wrench_request
from grasping_simulation.ros_testing import send_gripper_command, wait_for_active_controllers
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
from mujoco_ros2_control_msgs.srv import ApplyExternalWrench
import numpy as np
import pytest
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action.client import ActionClient
from rclpy.client import Client
from rclpy.node import Node

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
OBJECT = 'cylinder_d50'
GOALS = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.8)}
SEGMENT = 0.05  # s
AGREEMENT = 0.25  # relative displacement difference, segmented vs continuous
MAX_GAP = 0.02  # s of simulation time between two segments
RETENTION_LIMIT = 5e-3  # m


@pytest.mark.launch_test
@launch_testing.parametrize('system', sorted(GOALS))  # type: ignore[untyped-decorator]
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str) -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={
                    'system': system,
                    'object': OBJECT,
                    'evaluator_tools': 'true',
                }.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestSegmentedLoad(unittest.TestCase):
    """The non-blocking load against the plugin's own."""

    node: Node
    wrench: Client
    parameters: Client

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_segmented_load')
        wait_for_active_controllers(
            cls.node, {'joint_state_broadcaster', 'gripper_controller'}, timeout=60.0
        )
        cls.wrench = cls.node.create_client(ApplyExternalWrench, APPLY_WRENCH)
        cls.parameters = cls.node.create_client(
            GetParameters, f'/{observations.SIMULATOR_NODE}/get_parameters'
        )

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _evaluator(self, system: str) -> RosEvaluator:
        evaluator = RosEvaluator(self.node, scenes.pedestal_height(system, OBJECT))
        evaluator.wait_ready(30.0)
        return evaluator

    def _parameter_latency(self) -> float:
        """Return the wall time a simulator parameter request takes."""
        self.assertTrue(self.parameters.wait_for_service(timeout_sec=10.0))
        sent = time.monotonic()
        future = self.parameters.call_async(GetParameters.Request(names=['use_sim_time']))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.done())  # type: ignore[no-untyped-call]
        return time.monotonic() - sent

    def test_1_segmented_load_does_not_block_the_simulator(self, system: str) -> None:
        evaluator = self._evaluator(system)
        evaluator.reset()
        evaluator.settle(0.3)
        window = 1.0
        load, _ = evaluator.start_load((0.0, 0.0, -0.5), window, SEGMENT)
        began = time.monotonic()
        self.assertFalse(load.done())  # start_load returned at once
        evaluator.settle(0.2)
        latencies = [self._parameter_latency() for _ in range(5)]
        record = evaluator.wait_load(load)
        print(
            f'{system}: segmented: parameter latencies {np.round(latencies, 3)} s; '
            f'{record.to_dict()} (wall {time.monotonic() - began:.2f} s)'
        )
        self.assertTrue(record.complete, record.error)
        self.assertLess(max(latencies), SEGMENT + 0.1)
        self.assertAlmostEqual(record.covered_s, window, places=6)
        self.assertLess(max(record.gaps_s), MAX_GAP)
        self.assertEqual(len(record.segments), round(window / SEGMENT))

        # The continuous load: a parameter request waits for its end.
        self.assertTrue(self.wrench.wait_for_service(timeout_sec=10.0))
        start = evaluator.latest()
        assert start is not None
        future = self.wrench.call_async(
            wrench_request((0.0, 0.0, -0.5), start.orientation, window)
        )
        evaluator.settle(0.2)
        blocked = self._parameter_latency()
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        print(f'{system}: continuous: parameter latency {blocked:.3f} s')
        self.assertGreater(blocked, 0.5 * window)
        evaluator.reset()

    def test_2_lateral_load_agrees_with_the_continuous_load(self, system: str) -> None:
        evaluator = self._evaluator(system)
        moved = {}
        for kind in ('continuous', 'segmented'):
            evaluator.reset()
            evaluator.settle(0.3)
            if kind == 'continuous':
                measurement = evaluator.apply_load((2.0, 0.0, 0.0), 0.3)
                self.assertTrue(measurement.applied)
                moved[kind] = measurement.end.position - measurement.start.position
            else:
                load, start = evaluator.start_load((2.0, 0.0, 0.0), 0.3, SEGMENT)
                record = evaluator.wait_load(load)
                self.assertTrue(record.complete, record.error)
                # Measured as apply_load: the window after the load's start.
                evaluator.wait_until(record.start + 0.3, 30.0)
                end = evaluator.sample_at(record.start + 0.3)
                assert end is not None
                moved[kind] = end.position - start.position
        shown = {kind: np.round(value * 1e3, 2).tolist() for kind, value in moved.items()}
        print(f'{system}: lateral displacement (mm) {shown}')
        continuous, segmented = moved['continuous'], moved['segmented']
        self.assertGreater(segmented[0], 0.005)
        self.assertLess(abs(segmented[1]), abs(segmented[0]) / 4)
        self.assertLess(
            abs(np.linalg.norm(segmented) - np.linalg.norm(continuous)),
            AGREEMENT * np.linalg.norm(continuous),
        )
        evaluator.reset()

    def test_3_reference_load_gives_the_same_retention_label(self, system: str) -> None:
        evaluator = self._evaluator(system)
        open_goal, closing_goal = GOALS[system]
        gripper = ActionClient(  # type: ignore[no-untyped-call]
            self.node, ParallelGripperCommand, '/gripper_controller/gripper_cmd'
        )
        displacement = {}
        try:
            for kind in ('continuous', 'segmented'):
                send_gripper_command(self.node, gripper, open_goal, 20.0)
                evaluator.reset()
                evaluator.settle(0.3)
                self.assertTrue(
                    send_gripper_command(self.node, gripper, closing_goal, 20.0).stalled
                )
                evaluator.settle(0.5)
                evaluator.remove_support()
                evaluator.settle(0.3)
                if kind == 'continuous':
                    displacement[kind] = evaluator.apply_load((0.0, 0.0, -5.0), 1.0).displacement_m
                else:
                    load, start = evaluator.start_load((0.0, 0.0, -5.0), 1.0, SEGMENT)
                    record = evaluator.wait_load(load)
                    self.assertTrue(record.complete, record.error)
                    displacement[kind] = evaluator.displacement(start, record.start + 1.0)
        finally:
            send_gripper_command(self.node, gripper, open_goal, 20.0)
            evaluator.reset()
        shown = {kind: round(value * 1e3, 3) for kind, value in displacement.items()}
        print(f'{system}: reference load displacement (mm) {shown}')
        labels = {kind: value <= RETENTION_LIMIT for kind, value in displacement.items()}
        self.assertEqual(labels['continuous'], labels['segmented'])

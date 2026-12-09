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
The evaluator tools work through the ROS 2 simulation (evaluator_tools:=true).

With the removable support (both grippers, servo models, ``cylinder_d50``):

- the tools are offered only under ``/evaluator`` (and the simulator's own
  reset_world), not under the upstream names;
- the object rests on the free support as on the static pedestal;
- removing the support drops an ungrasped object, and reset_world restores
  the object (optionally offset) and the support;
- a lateral load pushes a resting object in the requested world direction;
- a grasped object stays in place when the support is removed; under the
  reference load (5 N down) the Robotiq servo model holds it and the Franka
  servo model does not (its 100 N/m position servo squeezes a 50 mm object
  with about 2.5 N; headless: 117 mm and 1.2 mm), so the measurement sees
  both labels.
"""

from pathlib import Path
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_simulation import observations, scenes
from grasping_simulation.ros_evaluation import RosEvaluator
from grasping_simulation.ros_testing import send_gripper_command, wait_for_active_controllers
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import numpy as np
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
OBJECT = 'cylinder_d50'
# Gripper -> (open goal, closing goal) of the servo model.
GOALS = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.8)}
REST_TOLERANCE = 0.5e-3  # m
# The Robotiq servo grip sags 0.48-0.53 mm under cylinder_d50's weight once
# the support is removed (measured; the Franka 0.015 mm).
SAG_LIMIT = 1e-3  # m
RETENTION_LIMIT = 5e-3  # m, the scenario set's retention criterion
# Gripper -> whether its servo model retains OBJECT under the reference load.
RETAINS = {'franka_hand': False, 'robotiq_2f85': True}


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


class TestEvaluatorTools(unittest.TestCase):
    """Support removal, resets and loads through ROS 2."""

    node: Node

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_evaluator_tools')
        wait_for_active_controllers(
            cls.node, {'joint_state_broadcaster', 'gripper_controller'}, timeout=60.0
        )

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _evaluator(self, system: str) -> RosEvaluator:
        evaluator = RosEvaluator(self.node, scenes.pedestal_height(system, OBJECT))
        evaluator.wait_ready(30.0)
        return evaluator

    def _grasp_point(self, system: str) -> tuple[float, float, float]:
        return (0.0, 0.0, scenes.GRIPPERS[system].grasp_height)

    def test_0_controller_spawner_finished(
        self, proc_info: launch_testing.ActiveProcInfoHandler
    ) -> None:
        proc_info.assertWaitForShutdown(process='spawner', timeout=60)

    def test_1_tools_are_only_under_evaluator(self) -> None:
        self._evaluator(next(iter(GOALS)))
        services = {name for name, _ in self.node.get_service_names_and_types()}
        for service in observations.EVALUATOR_SERVICES:
            self.assertIn(service, services)
        for source in observations.EVALUATOR_REMAPPINGS:
            self.assertNotIn(source, services)
        # The external-wrench plugin's markers show the evaluator's loads:
        # published under the evaluator namespace only.
        for topic in observations.EVALUATOR_TOOL_TOPICS:
            publishers = self.node.get_publishers_info_by_topic(topic)
            self.assertEqual({p.node_name for p in publishers}, {observations.SIMULATOR_NODE})
        for source in observations.EVALUATOR_REMAPPINGS:
            self.assertEqual(self.node.get_publishers_info_by_topic(source), [], source)

    def test_2_support_removal_drops_an_ungrasped_object(self, system: str) -> None:
        evaluator = self._evaluator(system)
        evaluator.reset()
        rest = evaluator.settle(0.5)
        np.testing.assert_allclose(rest.position, self._grasp_point(system), atol=REST_TOLERANCE)
        evaluator.remove_support()
        fallen = evaluator.settle(0.5)
        self.assertLess(fallen.position[2], rest.position[2] - 0.05)

        offset = (0.002, -0.001, scenes.GRIPPERS[system].grasp_height)
        evaluator.reset(offset)
        restored = evaluator.settle(0.5)
        np.testing.assert_allclose(restored.position, offset, atol=REST_TOLERANCE)

    def test_3_lateral_load_pushes_in_the_world_direction(self, system: str) -> None:
        evaluator = self._evaluator(system)
        evaluator.reset()
        evaluator.settle(0.3)
        measurement = evaluator.apply_load((2.0, 0.0, 0.0), 0.3)
        self.assertTrue(measurement.applied)
        moved = measurement.end.position - measurement.start.position
        self.assertGreater(moved[0], 0.005)
        self.assertLess(abs(moved[1]), abs(moved[0]) / 4)
        evaluator.reset()

    def test_4_reference_load_on_a_grasped_object(self, system: str) -> None:
        evaluator = self._evaluator(system)
        open_goal, closing_goal = GOALS[system]
        gripper = ActionClient(  # type: ignore[no-untyped-call]
            self.node, ParallelGripperCommand, '/gripper_controller/gripper_cmd'
        )
        try:
            evaluator.reset()
            evaluator.settle(0.3)
            self.assertTrue(send_gripper_command(self.node, gripper, closing_goal, 20.0).stalled)
            held = evaluator.settle(0.5)
            evaluator.remove_support()
            unsupported = evaluator.settle(0.3)
            moved = unsupported.position - held.position
            print(f'{system}: moved at support removal {np.round(moved * 1e3, 3)} mm')
            # Removing the support does not push the object: the support moves
            # away horizontally. The object may sag as the grip takes its
            # weight.
            self.assertLess(np.linalg.norm(moved[:2]), REST_TOLERANCE)
            self.assertLess(abs(moved[2]), SAG_LIMIT)
            measurement = evaluator.apply_load((0.0, 0.0, -5.0), 1.0)
            self.assertTrue(measurement.applied)
            retained = measurement.displacement_m <= RETENTION_LIMIT
            self.assertEqual(retained, RETAINS[system], measurement.displacement_m)
            # The load acted: the object moved down, if only slightly.
            self.assertLess(measurement.end.position[2], measurement.start.position[2])
        finally:
            send_gripper_command(self.node, gripper, open_goal, 20.0)
            evaluator.reset()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

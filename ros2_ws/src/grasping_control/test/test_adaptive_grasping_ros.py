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
End to end: the frozen adaptive controller through ROS 2 on the force_pid simulation.

For each gripper, the simulation and gateway (gripper_control.launch.py,
with cylinder_d50 at the grasp point) run; the test creates the
application side as the benchmark does (session over the gateway action,
joint states, the effort-adjustment service) and runs one adaptive trial
on the declared category ``medium`` with release. It checks:

- the grasp settles on the object: a potential contact, then observation
  over the whole window (termination ``window_elapsed``);
- the only effort rule moved the limit from the contact effort to the
  frozen hold effort through the gateway, within the configured budget;
- Franka's free-motion approach is a separate move, and its speed change
  happens before the grasp (no new trajectory under load);
- completion is not success: the outcome is UNKNOWN;
- the record holds no evaluator data.

Nothing is measured on the object: whether the hold effort retains
anything better is the benchmark's question, not this test's.
"""

import json
from pathlib import Path
import tempfile
import threading
import unittest

from ament_index_python.packages import get_package_share_directory
from grasping_control.application.adaptive import AdaptiveController
from grasping_control.application.adaptive_config import AdaptiveConfig, load_adaptive_config
from grasping_control.application.grippers import create_session
from grasping_control.application.node import wait_until_ready
from grasping_control.application.recording import TrialRecorder
from grasping_control.application.ros import bind_session, GatewayTransport, JointStateSource
from grasping_control.application.selection import TaskContext
from grasping_control.capabilities import load_capabilities
from grasping_control.sensing.calibration import load_calibrations
from grasping_simulation import observations
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
CONFIG = Path(get_package_share_directory('grasping_control')) / 'config'
STARTUP_TIMEOUT_S = 90.0
SIM_TIME = Parameter('use_sim_time', value=True)  # type: ignore[no-untyped-call]
EVALUATOR_KEYS = {'evaluator', 'evaluator_label', 'ground_truth', 'displacement_m', 'retained'}


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system', ['franka_hand', 'robotiq_2f85']
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str) -> launch.LaunchDescription:
    arguments = {'system': system, 'object': 'cylinder_d50', 'actuation': 'force_pid'}
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'), launch_arguments=arguments.items()
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


def _keys(value: object) -> set[str]:
    if isinstance(value, dict):
        return set(value) | {k for item in value.values() for k in _keys(item)}
    if isinstance(value, list):
        return {k for item in value for k in _keys(item)}
    return set()


class TestAdaptiveGrasping(unittest.TestCase):
    """One frozen adaptive trial end to end on one simulated gripper."""

    def test_one_adaptive_trial(self, system: str) -> None:
        rclpy.init()
        catalog = load_capabilities()
        config = load_adaptive_config(catalog, CONFIG / 'adaptive_controllers.yaml')
        node = rclpy.create_node(
            'adaptive_test_application',
            parameter_overrides=[SIM_TIME],
        )
        transport = GatewayTransport(node)
        source = JointStateSource(node)
        session = create_session(catalog, system, 'trajectory', transport, source)
        bind_session(node, session)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()
        try:
            self.assertEqual(wait_until_ready(transport, session, STARTUP_TIMEOUT_S), '')
            controller = AdaptiveController(session, config, load_calibrations(), transport)
            trial = controller.run(
                TaskContext('adaptive-1', object_category='medium', release_after=True)
            )
            path = Path(tempfile.mkdtemp(prefix='adaptive_')) / 'trials.jsonl'
            record = TrialRecorder(path).write(trial)
        finally:
            executor.shutdown(timeout_sec=1.0)
            spinner.join(timeout=2.0)
            node.destroy_node()  # type: ignore[no-untyped-call]
            rclpy.shutdown()
        self._check(system, config, record, json.loads(path.read_text(encoding='utf-8')))

    def _check(
        self,
        system: str,
        config: AdaptiveConfig,
        record: dict[str, object],
        written: dict[str, object],
    ) -> None:
        self.assertEqual(record, written)
        policy = written['policy']
        assert isinstance(policy, dict)
        self.assertEqual(policy['termination'], 'window_elapsed', policy['transitions'])
        states = [t['to'] for t in policy['transitions']]
        self.assertIn('potential_contact', states)
        self.assertIn('observing', states)
        self.assertIn('adjusting', states)
        self.assertEqual(states[-1], 'completed')
        # The contact effort rule moved the limit to the frozen hold effort.
        parameters = config.parameters(system, 'trajectory')
        self.assertEqual(policy['initial_effort'], parameters.contact_effort.value)
        self.assertEqual(policy['final_effort'], parameters.hold_effort.value)
        self.assertLessEqual(policy['adjustment_count'], parameters.max_adjustments)
        self.assertGreaterEqual(policy['adjustment_count'], 1)
        commands = written['commands']
        assert isinstance(commands, list)
        operations = [c['operation'] for c in commands]
        expected = ['open', 'grasp', 'release']
        if parameters.approach_until_margin_m is not None:
            expected = ['open', 'move', 'grasp', 'release']
        self.assertEqual(operations, expected)
        self.assertEqual(policy['outcome_label'], 'unknown')
        self.assertEqual(written['outcome']['label'], 'unknown')  # type: ignore[index]
        self.assertFalse(EVALUATOR_KEYS & _keys(written))
        self.assertNotIn(observations.EVALUATOR_NAMESPACE, json.dumps(written))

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
End to end: the conventional_grasp node on the force_pid simulation.

For each gripper, the simulation and gateway (gripper_control.launch.py,
with cylinder_d50 at the grasp point) run with the ``conventional_grasp``
node as its own process, in a namespace, running two trials with release
on the declared category ``medium`` and recording them. The test checks:

- the node finishes with status 0 after running both trials;
- each trial opens, grasps (the fingers settle on the 50 mm object: the
  gateway reports a stall) and releases, with the tuned profile's native
  parameters;
- completion is not success: with no evidence about the object the
  application outcome is UNKNOWN;
- the two trials agree (same commands, statuses, parameters and outcome;
  the settled aperture within 1 mm): the baseline is deterministic up to
  the simulation's timing;
- evaluator separation: while it runs, the node subscribes only to
  policy-visible topics; its records hold no evaluator data (quantities
  only an evaluator has are listed as unavailable, without a value).
"""

import json
from pathlib import Path
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from grasping_control.application.profiles import load_profiles
from grasping_control.capabilities import load_capabilities
from grasping_simulation import observations
import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
import rclpy.node

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
NAMESPACE = '/conventional_test'
OBJECT_WIDTH = 0.05  # cylinder_d50
TRIALS = 2
# The node's own subscriptions besides the policy-visible topics.
INFRASTRUCTURE = {
    '/parameter_events',
    '/gripper/command/_action/feedback',
    '/gripper/command/_action/status',
}
EVALUATOR_KEYS = {'evaluator', 'evaluator_label', 'ground_truth', 'displacement_m', 'retained'}


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system', ['franka_hand', 'robotiq_2f85']
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(
    system: str,
) -> tuple[launch.LaunchDescription, dict[str, object]]:
    record = Path(tempfile.mkdtemp(prefix='conventional_')) / 'trials.jsonl'
    arguments = {'system': system, 'object': 'cylinder_d50', 'actuation': 'force_pid'}
    application = launch_ros.actions.Node(
        package='grasping_control',
        executable='conventional_grasp',
        name='conventional_grasp',
        namespace=NAMESPACE,
        parameters=[
            {
                'gripper': system,
                'object_category': 'medium',
                'trials': TRIALS,
                'release_after': True,
                'record_file': str(record),
                'startup_timeout_s': 90.0,
                'use_sim_time': True,
            }
        ],
        output='screen',
    )
    description = launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'), launch_arguments=arguments.items()
            ),
            application,
            launch_testing.actions.ReadyToTest(),
        ]
    )
    return description, {'application': application, 'record': record}


def _dicts(value: object) -> list[dict[str, object]]:
    if isinstance(value, dict):
        found = [value]
        for item in value.values():
            found += _dicts(item)
        return found
    if isinstance(value, list):
        return [d for item in value for d in _dicts(item)]
    return []


class TestConventionalGrasping(unittest.TestCase):
    """The conventional baseline end to end on one simulated gripper."""

    def test_both_trials_run_and_are_recorded(
        self,
        proc_info: launch_testing.ProcInfoHandler,
        application: launch_ros.actions.Node,
        record: Path,
        system: str,
    ) -> None:
        self._check_subscriptions()  # while the node runs
        proc_info.assertWaitForShutdown(process=application, timeout=240)
        self.assertEqual(proc_info[application].returncode, 0)
        trials = [json.loads(line) for line in record.read_text(encoding='utf-8').splitlines()]
        self.assertEqual([t['trial_id'] for t in trials], ['trial-1', 'trial-2'])
        profiles = load_profiles(load_capabilities())
        profile = profiles.profiles[system, 'trajectory', 'medium']
        settled = []
        for trial in trials:
            self.assertEqual(trial['profile_id'], profile.profile_id)
            self.assertEqual(trial['profile_version'], profiles.version)
            operations = [c['operation'] for c in trial['commands']]
            self.assertEqual(operations, ['open', 'grasp', 'release'])
            statuses = [c['result']['status'] for c in trial['commands']]
            self.assertEqual(statuses, ['succeeded', 'succeeded', 'succeeded'])
            grasp = trial['commands'][1]
            self.assertTrue(grasp['result']['stalled'])  # settled on the object
            self.assertEqual(grasp['native']['speed'], profile.speed.value)
            self.assertEqual(grasp['native']['effort'], profile.effort.value)
            aperture = grasp['result']['final_observation']['observation']['readings']['aperture'][
                'value'
            ]
            self.assertAlmostEqual(aperture, OBJECT_WIDTH, delta=0.006)
            settled.append(aperture)
            # Completion is not success: the application has no evidence about the object.
            self.assertEqual(trial['outcome']['label'], 'unknown')
            self.assertEqual(trial['retries'], 0)
            self.assertEqual(trial['errors'], [])
            self._check_no_evaluator_data(trial)
        first, second = trials
        self.assertEqual(
            first['command_ids'], ['trial-1-open', 'trial-1-grasp', 'trial-1-release']
        )
        self.assertEqual(
            second['command_ids'], ['trial-2-open', 'trial-2-grasp', 'trial-2-release']
        )
        self.assertEqual(
            [(c['operation'], c['native']) for c in first['commands']],
            [(c['operation'], c['native']) for c in second['commands']],
        )
        self.assertEqual(first['outcome']['label'], second['outcome']['label'])
        self.assertAlmostEqual(settled[0], settled[1], delta=0.001)

    def _check_subscriptions(self) -> None:
        """Check that the node subscribes to policy-visible topics only."""
        rclpy.init()
        probe = rclpy.create_node('conventional_probe')
        try:
            expected = {'/joint_states', '/gripper/command_outcomes'}
            topics: set[str] = set()
            deadline = time.monotonic() + 60.0
            # The node creates its subscriptions after start-up: wait for them,
            # then read the full set once more a moment later.
            while not expected <= topics and time.monotonic() < deadline:
                topics = self._subscriptions(probe)
            if expected <= topics:
                rclpy.spin_once(probe, timeout_sec=1.0)
                topics |= self._subscriptions(probe)
            self.assertIn('/joint_states', topics)
            self.assertIn('/gripper/command_outcomes', topics)
            self.assertFalse(any(observations.is_evaluator_topic(t) for t in topics), topics)
            allowed = set(observations.POLICY_TOPICS) | INFRASTRUCTURE
            self.assertLessEqual(topics, allowed, topics - allowed)
        finally:
            probe.destroy_node()  # type: ignore[no-untyped-call]
            rclpy.shutdown()

    @staticmethod
    def _subscriptions(probe: rclpy.node.Node) -> set[str]:
        rclpy.spin_once(probe, timeout_sec=0.2)
        if ('conventional_grasp', NAMESPACE) not in probe.get_node_names_and_namespaces():
            return set()
        found = probe.get_subscriber_names_and_types_by_node('conventional_grasp', NAMESPACE)
        return {name for name, _ in found}

    def _check_no_evaluator_data(self, trial: dict[str, object]) -> None:
        """Check that a record holds no evaluator data (structurally)."""
        dicts = _dicts(trial)
        self.assertFalse(EVALUATOR_KEYS & {key for d in dicts for key in d})
        self.assertNotIn(observations.EVALUATOR_NAMESPACE, json.dumps(trial))
        # Quantities only an evaluator has (object pose, grasp force, ...) are
        # listed as unavailable, never with a value.
        readings = [d for d in dicts if {'status', 'unit', 'value', 'reason'} <= set(d)]
        self.assertTrue(readings)
        for reading in readings:
            if reading['status'] == 'unavailable':
                self.assertIsNone(reading['value'])
        for pose in (d['object_pose'] for d in dicts if 'object_pose' in d):
            self.assertIsInstance(pose, dict)
            assert isinstance(pose, dict)
            self.assertEqual((pose['status'], pose['value']), ('unavailable', None))

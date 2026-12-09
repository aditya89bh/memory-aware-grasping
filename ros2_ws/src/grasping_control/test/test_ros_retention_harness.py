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
The ROS 2 retention harness keeps application and evaluator data apart.

Runs benchmarks/ros_retention/measure.py (its own launches of the Robotiq
with the gateway and the evaluator tools, in this test's isolated domain)
on two scenarios with the reference load: ``cylinder_d50`` (validation),
which the frozen profile retains, and the light 25 mm
``cyl_s025_h060_m0050_f100`` (development), which the closing fingers knock
off the pedestal (headless: not retained at every placement). Checks:

- every trial has one application record and one evaluation record, with
  the same trial id, and nothing else joins them;
- the application records contain no evaluator field, label or topic,
  and the application node subscribed only to policy topics;
- the evaluator measured and labelled both outcomes.
"""

import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest

REPOSITORY = Path(__file__).resolve().parents[4]
HARNESS = REPOSITORY / 'benchmarks' / 'ros_retention' / 'measure.py'
POLICY_SUBSCRIPTIONS = {
    '/clock',
    '/gripper/command/_action/feedback',
    '/gripper/command/_action/status',
    '/gripper/command_outcomes',
    '/joint_states',
}
EXPECTED = {'cylinder_d50': 'retained', 'cyl_s025_h060_m0050_f100': 'not_retained'}


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    # The harness launches the simulation itself, once per object.
    return launch.LaunchDescription([launch_testing.actions.ReadyToTest()])


def _harness() -> object:
    spec = importlib.util.spec_from_file_location('ros_retention_measure', HARNESS)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class TestRosRetentionHarness(unittest.TestCase):
    """Application and evaluator records of the same trials, kept apart."""

    def test_records_are_separate_and_labelled(self) -> None:
        harness = _harness()
        scenarios = harness.load_scenarios()  # type: ignore[attr-defined]
        chosen = harness.select(  # type: ignore[attr-defined]
            scenarios,
            ['development', 'validation'],
            ['robotiq_2f85'],
            sorted(EXPECTED),
            ['down_5n'],
            1,
        )
        self.assertEqual(len(chosen), 2)
        output = Path(tempfile.mkdtemp(prefix='ros_retention_'))
        summary = harness.run(chosen, scenarios, output)  # type: ignore[attr-defined]
        self.assertEqual(summary['problems'], [])

        application_text = (output / 'application.jsonl').read_text(encoding='utf-8')
        application = [json.loads(line) for line in application_text.splitlines()]
        evaluation = [
            json.loads(line)
            for line in (output / 'evaluation.jsonl').read_text(encoding='utf-8').splitlines()
        ]
        trials = [record['trial_id'] for record in application if 'trial_id' in record]
        self.assertEqual(sorted(trials), sorted(r['trial_id'] for r in evaluation))
        self.assertEqual(len(trials), 2)

        for word in ('evaluator', 'retained', 'displacement', 'odometry', 'apply_wrench'):
            self.assertNotIn(word, application_text)
        for subscriptions in summary['application_subscriptions'].values():
            self.assertLessEqual(set(subscriptions), POLICY_SUBSCRIPTIONS)

        for record in evaluation:
            self.assertEqual(record['label'], EXPECTED[record['object_name']], record)
            self.assertEqual(record['source'], 'evaluator:ros2')

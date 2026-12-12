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
End to end: optional experience recording by the conventional node (04C C37-C38).

For each gripper, the simulation and gateway (gripper_control.launch.py,
with cylinder_d50 at the grasp point) run with the ``conventional_grasp``
node as its own process, recording two trials (category ``medium``, with
release) to a trial record file **and** to an SQLite experience store.
The test checks:

- the node finishes with status 0 and the trials are those of the
  conventional baseline (open, grasp, release with the frozen profile's
  native parameters): recording leaves the trials unchanged;
- the store holds one experience per trial, traceable to its record
  (the source hash), for this gripper only, with the outcome ``unknown``
  and indirect reliability (no retention sensor);
- the database file (its full SQL dump) holds no evaluator data, no
  evaluator namespace and no readable trial id.
"""

import json
from pathlib import Path
import sqlite3
import tempfile
import unittest

from ament_index_python.packages import get_package_share_directory
from grasping_control.application.profiles import load_profiles
from grasping_control.capabilities import load_capabilities
from grasping_control.memory.conversion import source_sha256
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
from grasping_simulation import observations
import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
NAMESPACE = '/experience_test'
TRIALS = 2
EVALUATOR_WORDS = ('evaluator', 'ground_truth', 'displacement', 'retained_label', 'pedestal')


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system', ['franka_hand', 'robotiq_2f85']
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(
    system: str,
) -> tuple[launch.LaunchDescription, dict[str, object]]:
    directory = Path(tempfile.mkdtemp(prefix='experience_'))
    record = directory / 'trials.jsonl'
    database = directory / 'experiences.db'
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
                'experience_db': str(database),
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
    return description, {'application': application, 'record': record, 'database': database}


class TestExperienceRecording(unittest.TestCase):
    """Two conventional trials recorded as experiences on one simulated gripper."""

    def test_trials_are_recorded_as_experiences(
        self,
        proc_info: launch_testing.ProcInfoHandler,
        application: launch_ros.actions.Node,
        record: Path,
        database: Path,
        system: str,
    ) -> None:
        proc_info.assertWaitForShutdown(process=application, timeout=240)
        self.assertEqual(proc_info[application].returncode, 0)
        trials = [json.loads(line) for line in record.read_text(encoding='utf-8').splitlines()]
        self.assertEqual(len(trials), TRIALS)
        # The trials are the conventional baseline's: recording changed nothing.
        profiles = load_profiles(load_capabilities())
        profile = profiles.profiles[system, 'trajectory', 'medium']
        for trial in trials:
            self.assertEqual(
                [c['operation'] for c in trial['commands']], ['open', 'grasp', 'release']
            )
            self.assertEqual([c['result']['status'] for c in trial['commands']], ['succeeded'] * 3)
            grasp = trial['commands'][1]
            self.assertEqual(grasp['native']['speed'], profile.speed.value)
            self.assertEqual(grasp['native']['effort'], profile.effort.value)
            self.assertEqual(trial['outcome']['label'], 'unknown')

        store = SqliteExperienceStore(database)
        try:
            self.assertEqual(store.count(ExperienceFilter()), TRIALS)
            self.assertEqual(store.count(ExperienceFilter(gripper_id=system)), TRIALS)
            experiences = store.find(ExperienceFilter())
        finally:
            store.close()
        self.assertEqual(
            sorted(e.provenance['source_sha256'] for e in experiences),
            sorted(source_sha256(t) for t in trials),
        )
        for experience in experiences:
            self.assertEqual(experience.hardware.gripper_id, system)
            self.assertEqual(experience.outcome.label.value, 'unknown')
            self.assertEqual(experience.outcome.reliability.value, 'indirect')

        connection = sqlite3.connect(database)
        try:
            dump = '\n'.join(connection.iterdump())
        finally:
            connection.close()
        for word in EVALUATOR_WORDS:
            self.assertNotIn(word, dump)
        self.assertNotIn(observations.EVALUATOR_NAMESPACE, dump)
        for trial in trials:
            self.assertNotIn(f'"{trial["trial_id"]}"', dump)

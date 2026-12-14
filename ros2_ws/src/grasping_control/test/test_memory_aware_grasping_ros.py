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
End to end: the memory-aware policy through ROS 2 on both grippers (05A C24).

For each gripper, the simulation and gateway (gripper_control.launch.py,
with cylinder_d50 at the grasp point) run, and the test runs two
memory-aware trials over the gateway, each recorded into its own SQLite
store, as the node does:

- **fallback**: an empty store. The decision falls back and the trial is
  the frozen adaptive controller's: the grasp is sent with the frozen
  contact effort, the hold rule moves it to the frozen hold effort.
- **memory**: a store with three SYNTHETIC confirmed successes at 10 %
  above the frozen initial effort (labelled test fixtures, accepted only by
  the test's confirmation policy). The grasp is sent with that effort
  through the real gateway; the hold rule, limits and budgets are the
  frozen controller's.

Both decisions are audited before use and linked to the recorded trial;
the records hold no evaluator data; the outcome stays UNKNOWN. The memory
trial shows the parameters reach the gripper. It says nothing about
whether they grasp better.
"""

import json
from pathlib import Path
import tempfile
import threading
import unittest

from ament_index_python.packages import get_package_share_directory
from grasping_control.application.adaptive import AdaptiveController
from grasping_control.application.grippers import create_session
from grasping_control.application.memory_aware import (
    BASELINE,
    MEMORY,
    MemoryAwareController,
    MemoryAwareTrial,
)
from grasping_control.application.node import wait_until_ready
from grasping_control.application.recording import TrialRecorder
from grasping_control.application.ros import bind_session, GatewayTransport, JointStateSource
from grasping_control.application.selection import TaskContext
from grasping_control.capabilities import load_capabilities
from grasping_control.memory.advisor import MemoryAdvisor
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.sensing.calibration import load_calibrations
from grasping_simulation import observations
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
from memory_fixtures import (
    baseline,
    confirmed,
    decision_time,
    ENVIRONMENT,
    FROZEN,
    OBJECT,
    SELECTION,
    SUCCESS,
    trial,
)
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from test_memory_aware_controller import _declared
from test_memory_recommendation import _store

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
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


def _initial_effort(system: str) -> float:
    value = baseline(system).parameters.initial_effort
    assert value is not None
    return value


def _task(trial_id: str) -> TaskContext:
    return TaskContext.from_mapping(
        {
            'trial_id': trial_id,
            'object_category': 'medium',
            'release_after': True,
            'object': _declared(OBJECT),
            'environment': _declared(ENVIRONMENT),
        }
    )


def _stores(system: str, directory: Path) -> dict[str, SqliteExperienceStore]:
    effort = _initial_effort(system) * 1.1
    history = [trial(n, system, effort=effort) for n in (1, 2, 3)]
    return {
        BASELINE: _store(directory / 'fallback.db', []),
        MEMORY: _store(directory / 'memory.db', [(t, confirmed(t, SUCCESS)) for t in history]),
    }


class TestMemoryAwareGrasping(unittest.TestCase):
    """A fallback and a memory trial end to end on one simulated gripper."""

    def test_fallback_and_memory_trials(self, system: str) -> None:
        directory = Path(tempfile.mkdtemp(prefix='memory_aware_'))
        stores = _stores(system, directory)
        rclpy.init()
        catalog = load_capabilities()
        node = rclpy.create_node('memory_aware_test_application', parameter_overrides=[SIM_TIME])
        transport = GatewayTransport(node)
        source = JointStateSource(node)
        session = create_session(catalog, system, 'trajectory', transport, source)
        bind_session(node, session)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()
        written: dict[str, dict[str, object]] = {}
        trials: dict[str, MemoryAwareTrial] = {}
        try:
            self.assertEqual(wait_until_ready(transport, session, STARTUP_TIMEOUT_S), '')
            adaptive = AdaptiveController(session, FROZEN, load_calibrations(), transport)
            for expected, store in stores.items():
                advisor = MemoryAdvisor(
                    store,
                    SELECTION,
                    FROZEN,
                    system,
                    'trajectory',
                    clock=lambda: decision_time(system),
                    log=store,
                )
                result = MemoryAwareController(adaptive, advisor).run(_task(f'memory-{expected}'))
                path = directory / f'{expected}.jsonl'
                TrialRecorder(path).write(result)
                trials[expected] = result
                written[expected] = json.loads(path.read_text(encoding='utf-8'))
        finally:
            executor.shutdown(timeout_sec=1.0)
            spinner.join(timeout=2.0)
            node.destroy_node()  # type: ignore[no-untyped-call]
            rclpy.shutdown()
        for expected, store in stores.items():
            self._check(system, expected, trials[expected], written[expected], store)

    def _check(
        self,
        system: str,
        expected: str,
        result: MemoryAwareTrial,
        written: dict[str, object],
        store: SqliteExperienceStore,
    ) -> None:
        self.assertEqual(result.source, expected)
        policy = written['policy']
        assert isinstance(policy, dict)
        self.assertEqual(policy['kind'], 'memory_aware')
        self.assertEqual(policy['parameter_selection']['source'], expected)
        self.assertEqual(policy['termination'], 'window_elapsed', policy['transitions'])
        parameters = FROZEN.parameters(system, 'trajectory')
        initial = _initial_effort(system) * (1.1 if expected == MEMORY else 1.0)
        commands = written['commands']
        assert isinstance(commands, list)
        grasp = next(c for c in commands if c['operation'] == 'grasp')
        self.assertAlmostEqual(grasp['requested']['effort']['value'], initial)
        self.assertAlmostEqual(policy['initial_effort'], initial)
        # The frozen hold rule and its budget, unchanged by memory.
        self.assertEqual(policy['final_effort'], parameters.hold_effort.value)
        self.assertGreaterEqual(policy['adjustment_count'], 1)
        self.assertLessEqual(policy['adjustment_count'], parameters.max_adjustments)
        self.assertEqual(written['outcome']['label'], 'unknown')  # type: ignore[index]
        self.assertFalse(EVALUATOR_KEYS & _keys(written))
        self.assertNotIn(observations.EVALUATOR_NAMESPACE, json.dumps(written))
        # Audited before use, linked after the trial.
        (decision,) = store.decisions(f'memory-{expected}')
        self.assertEqual(decision.decision_ref, result.advice.decision_ref)
        self.assertEqual(decision.source, expected)
        report = ExperienceRecorder(store).record(written)
        self.assertEqual(report.status, 'inserted', report.reason)
        self.assertTrue(report.decision_linked, report.reason)
        (linked,) = store.decisions(f'memory-{expected}')
        assert linked.execution is not None
        self.assertEqual(linked.execution['parameter_source'], expected)

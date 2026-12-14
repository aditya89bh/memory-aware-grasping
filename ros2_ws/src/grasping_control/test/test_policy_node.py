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
The node's policy selection and optional memory (05A C21; no ROS).

The policies are built on the kinematic test gripper's session, as the
node builds them on the gateway's. The memory store in the activation
test holds SYNTHETIC confirmed fixtures (memory_fixtures); it shows the
wiring, not that a recommended parameter works.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
import time

from grasping_control.application.adaptive import AdaptiveController
from grasping_control.application.conventional import ConventionalController
from grasping_control.application.memory_aware import (
    BASELINE,
    MEMORY,
    MemoryAwareController,
)
from grasping_control.application.node import (
    build_policy,
    BuiltPolicy,
    ConfigurationError,
    EXIT_OK,
    NodeSettings,
    Policy,
    run_trials,
)
from grasping_control.application.recording import trial_record
from grasping_control.memory.recording import ExperienceRecorder
from memory_fixtures import confirmed, decision_time, ENVIRONMENT, OBJECT, SUCCESS, trial
import pytest
from test_adaptive_controller import CATALOG, GRIPPERS, rig
from test_memory_aware_controller import _declared
from test_memory_recommendation import _store
import yaml


def _task_file(tmp_path: Path) -> Path:
    path = tmp_path / 'task.yaml'
    path.write_text(
        yaml.safe_dump({'object': _declared(OBJECT), 'environment': _declared(ENVIRONMENT)}),
        encoding='utf-8',
    )
    return path


def test_the_conventional_policy_stays_the_default() -> None:
    settings = NodeSettings('franka_hand')
    assert settings.policy == 'conventional'
    assert (settings.memory_db, settings.memory_config_file, settings.task_file) == ('', '', '')
    the = rig('franka_hand')
    built = build_policy(settings, the.session, the.effort, CATALOG)
    assert isinstance(built.controller, ConventionalController) and built.memory is None
    assert built.sources[0].name == 'conventional_profiles.yaml'


@pytest.mark.parametrize(
    ('values', 'match'),
    [
        ({'policy': 'learned'}, 'is not one of'),
        ({'policy': 'adaptive', 'memory_db': 'm.db'}, 'need the memory_aware policy'),
        ({'memory_config_file': 'c.yaml'}, 'need the memory_aware policy'),
        ({'adaptive_config_file': 'a.yaml'}, 'adaptive or memory_aware'),
        ({'policy': 'memory_aware', 'profiles_file': 'p.yaml'}, 'conventional policy'),
    ],
)
def test_policies_and_their_files_are_selected_independently(
    values: dict[str, object], match: str
) -> None:
    with pytest.raises(ConfigurationError, match=match):
        NodeSettings(**{'gripper': 'franka_hand', **values})  # type: ignore[arg-type]


def test_the_adaptive_policy_runs_the_frozen_configuration() -> None:
    the = rig('franka_hand')
    built = build_policy(
        NodeSettings('franka_hand', policy='adaptive'), the.session, the.effort, CATALOG
    )
    assert isinstance(built.controller, AdaptiveController) and built.memory is None
    assert built.controller.config.status == 'frozen'
    assert built.sources[0].name == 'adaptive_controllers.yaml'


def test_memory_aware_without_a_database_is_memory_off() -> None:
    the = rig('franka_hand')
    logged: list[str] = []
    settings = NodeSettings('franka_hand', policy='memory_aware')
    built = build_policy(settings, the.session, the.effort, CATALOG, logged.append)
    assert isinstance(built.controller, MemoryAwareController)
    assert built.controller.advisor is None and built.memory is None
    assert logged == ['memory-aware policy without memory_db: memory disabled (frozen adaptive)']


def test_memory_aware_with_a_database_reads_and_audits_it(tmp_path: Path) -> None:
    the = rig('franka_hand')
    settings = NodeSettings('franka_hand', policy='memory_aware', memory_db=str(tmp_path / 'm.db'))
    built = build_policy(settings, the.session, the.effort, CATALOG)
    assert isinstance(built.controller, MemoryAwareController)
    assert built.memory is not None and built.controller.advisor is not None
    assert [p.name for p in built.sources] == [
        'adaptive_controllers.yaml',
        'memory_selection.yaml',
    ]
    built.memory.close()


def test_a_missing_configuration_is_a_configuration_error(tmp_path: Path) -> None:
    the = rig('franka_hand')
    settings = NodeSettings(
        'franka_hand',
        policy='memory_aware',
        memory_db=str(tmp_path / 'm.db'),
        memory_config_file=str(tmp_path / 'absent.yaml'),
    )
    with pytest.raises(ConfigurationError):
        build_policy(settings, the.session, the.effort, CATALOG)


def test_the_task_file_declarations_reach_every_context(tmp_path: Path) -> None:
    settings = NodeSettings(
        'franka_hand', object_category='medium', task_file=str(_task_file(tmp_path))
    )
    (context,) = settings.contexts()
    assert context.declared_object.get('mass_kg').value == 0.25
    assert context.declared_environment.get('expected_load_direction').value == 'down'


@pytest.mark.parametrize('content', ['object: [1]\n', 'pose: {x: 1}\n', '- a\n', ': :\n'])
def test_a_malformed_task_file_is_refused(tmp_path: Path, content: str) -> None:
    path = tmp_path / 'task.yaml'
    path.write_text(content, encoding='utf-8')
    with pytest.raises((ConfigurationError, ValueError)):
        NodeSettings('franka_hand', task_file=str(path)).contexts()


def _simulated(built: BuiltPolicy, name: str) -> Policy:
    """Return the built policy on a fresh rig's simulated clock (the node's runs in real time)."""
    controller = built.controller
    the = rig(name)
    if isinstance(controller, AdaptiveController):
        return the.controller.with_config(controller.config)
    assert isinstance(controller, MemoryAwareController)
    return MemoryAwareController(
        the.controller.with_config(controller.adaptive.config), controller.advisor
    )


def _built(settings: NodeSettings, clock: Callable[[], float] = time.time) -> BuiltPolicy:
    the = rig(settings.gripper)
    return build_policy(settings, the.session, the.effort, CATALOG, clock=clock)


@GRIPPERS
def test_memory_off_trials_match_the_adaptive_policy(name: str) -> None:
    contexts = NodeSettings(name, object_category='medium').contexts()
    adaptive = _simulated(_built(NodeSettings(name, policy='adaptive')), name)
    aware = _simulated(_built(NodeSettings(name, policy='memory_aware')), name)
    plain = run_trials(adaptive, contexts, log=lambda _: None)
    memory = run_trials(aware, contexts, log=lambda _: None)
    assert plain.exit_status == memory.exit_status == EXIT_OK
    (a,), (m,) = plain.trials, memory.trials
    assert [(r.request.operation, r.request.effort) for r in a.record.results] == [
        (r.request.operation, r.request.effort) for r in m.record.results
    ]
    assert m.policy_record()['parameter_selection'] == {'source': BASELINE, 'decision_ref': None}


def test_the_node_wiring_uses_and_records_memory(tmp_path: Path) -> None:
    database = tmp_path / 'm.db'
    trials = [trial(n, effort=22.0) for n in (1, 2, 3)]
    _store(database, [(t, confirmed(t, SUCCESS)) for t in trials]).close()
    settings = NodeSettings(
        'franka_hand',
        policy='memory_aware',
        object_category='medium',
        memory_db=str(database),
        task_file=str(_task_file(tmp_path)),
    )
    built = _built(settings, clock=decision_time)
    assert built.memory is not None
    recorder = ExperienceRecorder(built.memory)
    summary = run_trials(
        _simulated(built, 'franka_hand'),
        settings.contexts(),
        lambda t: recorder.record(trial_record(t)),
        log=lambda _: None,
    )
    (result,) = summary.trials
    # Decided after the synthetic fixtures finished: they are history.
    assert result.policy_record()['parameter_selection']['source'] == MEMORY  # type: ignore[index]
    (report,) = recorder.reports
    assert report.status == 'inserted', report.reason
    assert report.decision_linked
    built.memory.close()

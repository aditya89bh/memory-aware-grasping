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
The memory-aware controller as an optional pre-grasp layer (05A C19).

Trials run on the kinematic test gripper through the real session and
gateway (test_adaptive_controller.rig) with the frozen adaptive
configuration. Past trials and confirmations in the advisor tests are
SYNTHETIC fixtures (memory_fixtures); they exercise the integration, not
any claim that a recommended parameter works.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, fields, replace
import json
from pathlib import Path

from grasping_control.application.adaptive_config import AdaptiveParameters
from grasping_control.application.memory_aware import (
    Advice,
    Advisor,
    BASELINE,
    Fallback,
    MEMORY,
    MemoryAwareController,
    MemoryAwareTrial,
)
from grasping_control.application.policy import MEMORY_AWARE
from grasping_control.application.selection import TaskContext
from grasping_control.memory.advisor import MemoryAdvisor
from grasping_control.memory.parameters import ParameterTuple
from grasping_control.memory.sqlite_store import SqliteExperienceStore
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
from test_adaptive_controller import GRIPPERS, rig
from test_memory_recommendation import _store, POLICY

INITIAL = ('open_aperture_m', 'approach_speed', 'contact_speed', 'contact_effort', 'hold_effort')


@dataclass(frozen=True)
class Given:
    """Fixed advice, as an advisor would give it."""

    parameters: ParameterTuple | None
    source: str = MEMORY
    decision_ref: str | None = 'mdec-' + '0' * 32

    def record(self) -> Mapping[str, object]:
        return {'source': self.source, 'decision_ref': self.decision_ref, 'note': 'test advice'}


class Fixed:
    """An advisor giving one advice and remembering the contexts it saw."""

    def __init__(self, advice: Advice) -> None:
        """Give ``advice`` every time."""
        self.advice = advice
        self.contexts: list[TaskContext] = []

    def advise(self, context: TaskContext) -> Advice:
        self.contexts.append(context)
        return self.advice


class Failing:
    """An advisor that cannot decide."""

    def advise(self, context: TaskContext) -> Advice:
        raise OSError('database unavailable')


def _controller(name: str, advisor: Advisor | None = None) -> MemoryAwareController:
    return MemoryAwareController(rig(name).controller.with_config(FROZEN), advisor)


def _run(controller: MemoryAwareController) -> MemoryAwareTrial:
    return controller.run(
        TaskContext.from_mapping({'trial_id': 'trial-1', 'object_category': 'medium'})
    )


def _behaviour(trial: MemoryAwareTrial) -> dict[str, object]:
    """Return what the controller did, without timestamps."""
    record = trial.adaptive.policy_record()
    return {
        'commands': [
            (r.request.operation.value, r.request.aperture_m, r.request.speed, r.request.effort)
            for r in trial.record.results
        ],
        'states': [t.target.value for t in trial.adaptive.transitions],
        'decisions': [(d.kind, d.state.value, d.reason) for d in trial.adaptive.decisions],
        'initial': record['initial_parameters'],
        'final': record['final_parameters'],
        'termination': record['termination'],
        'outcome': record['outcome_label'],
    }


def _adaptive_behaviour(name: str) -> dict[str, object]:
    controller = rig(name).controller.with_config(FROZEN)
    adaptive = controller.run(
        TaskContext.from_mapping({'trial_id': 'trial-1', 'object_category': 'medium'})
    )
    description = MemoryAwareController(controller).describe()
    return _behaviour(
        MemoryAwareTrial(adaptive, adaptive.record, description, Fallback('x'), BASELINE)
    )


def test_the_policy_is_memory_aware_on_the_frozen_adaptive_configuration() -> None:
    description = _controller('franka_hand').describe()
    assert description.kind == MEMORY_AWARE and description.uses_memory
    assert description.adapts_within_trial
    assert (description.config_version, description.config_sha256) == (
        FROZEN.version,
        FROZEN.sha256,
    )


@GRIPPERS
def test_memory_off_runs_the_frozen_adaptive_controller(name: str) -> None:
    trial = _run(_controller(name))
    assert trial.source == BASELINE
    assert trial.advice.record() == {
        'source': BASELINE,
        'fallback': 'memory disabled',
        'decision': None,
    }
    assert _behaviour(trial) == _adaptive_behaviour(name)


@GRIPPERS
def test_a_fallback_runs_the_frozen_adaptive_controller(name: str) -> None:
    trial = _run(_controller(name, Fixed(Fallback('insufficient evidence'))))
    assert trial.source == BASELINE and _behaviour(trial) == _adaptive_behaviour(name)
    assert trial.policy_record()['parameter_selection'] == {
        'source': BASELINE,
        'decision_ref': None,
    }


@GRIPPERS
def test_a_failing_advisor_falls_back(name: str) -> None:
    trial = _run(_controller(name, Failing()))
    assert trial.source == BASELINE and _behaviour(trial) == _adaptive_behaviour(name)
    assert trial.advice.record()['fallback'] == 'advisor failed: OSError: database unavailable'


@GRIPPERS
def test_a_recommended_tuple_sets_the_initial_parameters_only(name: str) -> None:
    frozen = baseline(name).parameters
    effort = frozen.initial_effort * 1.1  # type: ignore[operator]
    advisor = Fixed(Given(replace(frozen, initial_effort=effort)))
    controller = _controller(name, advisor)
    trial = _run(controller)
    assert trial.source == MEMORY
    grasp = next(r for r in trial.record.results if r.request.operation.value == 'grasp')
    assert grasp.request.effort is not None
    assert grasp.request.effort.value == pytest.approx(effort)
    record = trial.policy_record()
    assert record['initial_parameters']['effort'] == pytest.approx(effort)  # type: ignore[index]
    assert record['parameter_selection'] == {'source': MEMORY, 'decision_ref': 'mdec-' + '0' * 32}
    assert record['memory_decision'] == {
        'source': MEMORY,
        'decision_ref': 'mdec-' + '0' * 32,
        'note': 'test advice',
    }
    assert trial.record.provenance['policy'] == MEMORY_AWARE
    assert trial.record.provenance['parameter_source'] == MEMORY
    assert trial.record.provenance['memory_decision_ref'] == 'mdec-' + '0' * 32
    assert trial.record.provenance['config_sha256'] == FROZEN.sha256
    assert advisor.contexts[0].trial_id == 'trial-1'  # asked before the grasp, once
    assert controller.adaptive.config is FROZEN  # the frozen configuration is untouched


def test_limits_budgets_deadlines_and_recovery_are_unchanged() -> None:
    frozen = baseline().parameters
    controller = _controller('franka_hand')
    config = controller._override(
        TaskContext('t', 'medium'), replace(frozen, initial_effort=22.0, hold_effort=31.0)
    )
    assert not isinstance(config, str)
    changed = config.parameters('franka_hand', 'trajectory')
    original = FROZEN.parameters('franka_hand', 'trajectory')
    for field in fields(AdaptiveParameters):
        if field.name not in INITIAL:
            assert getattr(changed, field.name) == getattr(original, field.name), field.name
    assert changed.contact_effort.value == 22.0 and changed.hold_effort.value == 31.0
    assert changed.contact_effort.unit == original.contact_effort.unit


@pytest.mark.parametrize(
    ('change', 'reason'),
    [
        ({'initial_effort': 45.0}, 'initial_effort 45 outside the effort range [10, 40]'),
        ({'hold_effort': 5.0}, 'hold_effort 5 outside the effort range [10, 40]'),
        ({'effort_unit': 'N*m'}, 'effort unit N*m is not N'),
        ({'speed_unit': 'rad/s'}, 'speed unit rad/s is not m/s'),
        ({'contact_speed': None}, "missing ['contact_speed']"),
    ],
)
def test_the_layer_refuses_a_tuple_it_cannot_run(change: dict[str, object], reason: str) -> None:
    advice = Given(replace(baseline().parameters, **change))  # type: ignore[arg-type]
    trial = _run(_controller('franka_hand', Fixed(advice)))
    assert trial.source == BASELINE
    assert _behaviour(trial) == _adaptive_behaviour('franka_hand')
    recorded = trial.advice.record()
    assert recorded['fallback'] == f'recommended tuple refused: {reason}'
    assert recorded['decision'] == advice.record()


def _declared(entries: Mapping[str, object]) -> dict[str, object]:
    return {
        name: {'value': v.value, 'unit': v.unit, 'note': v.note}  # type: ignore[attr-defined]
        for name, v in entries.items()
        if name != 'category'
    }


def _task() -> TaskContext:
    return TaskContext.from_mapping(
        {
            'trial_id': 'trial-present',
            'object_category': 'medium',
            'object': _declared(OBJECT),
            'environment': _declared(ENVIRONMENT),
        }
    )


def _advisor(store: SqliteExperienceStore, gripper: str = 'franka_hand') -> MemoryAdvisor:
    return MemoryAdvisor(
        store, SELECTION, FROZEN, gripper, 'trajectory', clock=lambda: decision_time(gripper)
    )


def test_the_advisor_falls_back_on_empty_memory(tmp_path: Path) -> None:
    advice = _advisor(_store(tmp_path / 'm.db', [])).advise(_task())
    assert advice.source == BASELINE and advice.parameters is None
    recorded = advice.record()
    assert recorded['decision_ref'] == advice.decision_ref
    assert advice.decision_ref.startswith('mdec-') and len(advice.decision_ref) == 37
    assert recorded['trial_id'] == 'trial-present'
    json.dumps(recorded)


@GRIPPERS
def test_the_advisor_recommends_from_confirmed_successes(tmp_path: Path, name: str) -> None:
    effort = baseline(name).parameters.initial_effort * 1.1  # type: ignore[operator]
    trials = [trial(n, name, effort=effort) for n in (1, 2, 3)]
    store = _store(tmp_path / 'm.db', [(t, confirmed(t, SUCCESS)) for t in trials])
    advice = _advisor(store, name).advise(_task())
    assert advice.source == MEMORY
    assert advice.parameters is not None and advice.parameters.initial_effort == effort
    query = advice.record()['query']
    assert isinstance(query, dict)
    assert query['object_context']['contact_aperture_m']['source'] == 'unavailable'
    assert query['object_context']['mass_kg']['value'] == 0.25


def test_the_advisor_decision_ref_is_deterministic(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', [])
    assert (
        _advisor(store).advise(_task()).decision_ref
        == _advisor(store).advise(_task()).decision_ref
    )


def test_the_advisor_drives_the_controller(tmp_path: Path) -> None:
    trials = [trial(n, effort=22.0) for n in (1, 2, 3)]
    store = _store(tmp_path / 'm.db', [(t, confirmed(t, SUCCESS)) for t in trials])
    advisor = _advisor(store)
    controller = MemoryAwareController(rig('franka_hand').controller.with_config(FROZEN), advisor)
    result = controller.run(_task())
    assert result.source == MEMORY
    grasp = next(r for r in result.record.results if r.request.operation.value == 'grasp')
    assert grasp.request.effort is not None
    assert grasp.request.effort.value == 22.0
    selection = result.policy_record()['parameter_selection']
    assert selection['decision_ref'] == result.advice.decision_ref  # type: ignore[index]
    assert POLICY.accept_synthetic  # synthetic confirmations, accepted by the test policy only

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
Memory decision authority over initial and holding effort (06B C05, C06).

Decisions run against a real SQLite store and the as-of history; trials
run on the kinematic test gripper through the real session, the
adjustment path to the gateway and the frozen adaptive configuration
(``test_adaptive_controller.rig``). Past trials and labels are SYNTHETIC
fixtures and the holding-effort bound is enabled only in test variants of
selection 2.0.0 (the shipped file keeps it disabled): these tests show
what the controller does with a recommendation, not that one is right.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import fields, replace
import itertools
from pathlib import Path

from grasping_control.adjustment import Code
from grasping_control.application.adaptive_config import AdaptiveParameters
from grasping_control.application.adaptive_state import Termination
from grasping_control.application.memory_aware import (
    BASELINE,
    MEMORY,
    MemoryAwareController,
    MemoryAwareTrial,
    RECORD_SCHEMA,
)
from grasping_control.application.selection import TaskContext
from grasping_control.application.testing import FakeEffortTransport
from grasping_control.memory.eligibility_policy import (
    EligibilityPolicy,
    EVIDENCE_QUALITY_VERSION,
    SIM_SUPERVISED_VERSION,
)
from grasping_control.memory.evidence_quality import load_evidence_quality
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import finished_by
from grasping_control.memory.parameters import ParameterTuple
from grasping_control.memory.recommendation import recommend, Recommendation
from grasping_control.memory.selection_config import SelectionConfig
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from memory_fixtures import baseline, FROZEN, query, SELECTION, supervisory, trial
import pytest
from test_adaptive_controller import GRIPPERS, operations, Refusing, rig
from test_evidence_quality import _index, Clock
from test_memory_aware_controller import Fixed, Given
from test_selection_config_v2 import V2, with_hold

CRITERIA = ('evaluator-retention/2',)
CLASSIFICATION = {
    'success': 'retained',
    'failure': 'lost_during_load',
    'invalid': 'invalid_evaluation',
}
HOLD_ENABLED = with_hold((20.0, 2.5), (40.0, 4.5))
INITIAL = ('open_aperture_m', 'approach_speed', 'contact_speed', 'contact_effort', 'hold_effort')
Past = Sequence[tuple[Experience, str]]  # a past trial and its supervisory outcome


def _policy(config: SelectionConfig, quality: Path | None = None) -> EligibilityPolicy:
    """Return policy 2 (or 3 with ``quality``) pinned to ``config``."""
    if quality is None:
        return EligibilityPolicy(
            SIM_SUPERVISED_VERSION, 'frozen', config.version, config.sha256, CRITERIA
        )
    return EligibilityPolicy(
        EVIDENCE_QUALITY_VERSION,
        'development',
        config.version,
        config.sha256,
        CRITERIA,
        quality=load_evidence_quality(quality),
    )


def _decide(
    tmp_path: Path,
    past: Past,
    config: SelectionConfig = HOLD_ENABLED,
    policy: EligibilityPolicy | None = None,
    gripper: str = 'franka_hand',
) -> Recommendation:
    clock = Clock(0.0)
    store = SqliteExperienceStore(tmp_path / 'memory.db', clock=clock)
    for experience, outcome in past:
        clock.now = finished_by(experience) + 5.0
        store.insert(experience)
        clock.now += 60.0
        store.submit_supervisory_label(
            supervisory(experience, CLASSIFICATION[outcome], finished_by(experience) + 30.0)
        )
    return recommend(
        store, query(gripper), baseline(gripper), config, policy=policy or _policy(config)
    )


def _past(
    first: int,
    count: int,
    initial: float,
    hold: float,
    gripper: str = 'franka_hand',
    outcome: str = 'success',
) -> list[tuple[Experience, str]]:
    return [
        (trial(first + n, gripper, effort=initial, hold_effort=hold), outcome)
        for n in range(count)
    ]


def _fresh(tmp_path: Path, name: str) -> Path:
    path = tmp_path / name
    path.mkdir()
    return path


def _efforts(result: Recommendation) -> tuple[float | None, float | None]:
    return result.parameters.initial_effort, result.parameters.hold_effort


# C06 decisions ---------------------------------------------------------------------------


def test_memory_changes_the_initial_effort_only(tmp_path: Path) -> None:
    result = _decide(tmp_path, _past(1, 3, 22.0, 30.0))
    assert result.source == MEMORY and _efforts(result) == (22.0, 30.0)


def test_memory_changes_the_holding_effort_only(tmp_path: Path) -> None:
    result = _decide(tmp_path, _past(1, 3, 20.0, 40.0))
    assert result.source == MEMORY and _efforts(result) == (20.0, 40.0)
    assert result.constraints is not None
    (hold,) = [c for c in result.constraints.checks if c.name == 'hold_effort']
    assert hold.ok and hold.constraint == 'explicit range [20, 40] N'


def test_memory_changes_both_efforts(tmp_path: Path) -> None:
    result = _decide(tmp_path, _past(1, 3, 24.0, 40.0))
    assert result.source == MEMORY and _efforts(result) == (24.0, 40.0)


def test_the_robotiq_holding_effort_is_recommended_in_its_native_unit(tmp_path: Path) -> None:
    result = _decide(tmp_path, _past(1, 3, 2.5, 4.5, 'robotiq_2f85'), gripper='robotiq_2f85')
    assert result.source == MEMORY and _efforts(result) == (2.5, 4.5)
    assert result.parameters.effort_unit == 'N*m'


def test_insufficient_evidence_falls_back(tmp_path: Path) -> None:
    result = _decide(tmp_path, _past(1, 2, 20.0, 40.0))
    assert result.source == BASELINE and result.parameters == baseline().parameters
    assert result.reasons[0].startswith('insufficient evidence: 2 independent')


def test_invalid_historical_records_cannot_influence_selection(tmp_path: Path) -> None:
    # Three invalid evaluations at hold 40 N beside two successes: not enough.
    past = [*_past(1, 2, 20.0, 40.0), *_past(3, 3, 20.0, 40.0, outcome='invalid')]
    result = _decide(tmp_path, past)
    assert result.source == BASELINE
    assert result.eligibility is not None and not result.eligibility.negative
    rejected = [e for e in result.eligibility.entries if e.role == 'rejected']
    assert len(rejected) == 3 and all('invalid evaluation' in e.reasons[0] for e in rejected)


def test_incomplete_effort_grids_cannot_bias_a_recommendation(tmp_path: Path) -> None:
    # A hold sweep 20/30/40 N whose 30 N trial was never stored.
    sweep = [
        (trial(1, effort=20.0, hold_effort=20.0), 'success'),
        (None, 'not_stored'),
        (trial(3, effort=20.0, hold_effort=40.0), 'success'),
    ]
    others = [(trial(4, effort=20.0, hold_effort=40.0), 'success')]
    _index(
        tmp_path / 'index.json',
        [
            [(e, 'success' if e else 'not_stored') for e, _ in sweep],
            [(e, 'success') for e, _ in others],
        ],
    )
    policy = _policy(HOLD_ENABLED, tmp_path / 'index.json')
    past = [(e, o) for e, o in [*sweep, *others] if e is not None]
    result = _decide(tmp_path, past, policy=policy)
    assert result.source == BASELINE
    assert result.eligibility is not None
    reasons = [r for e in result.eligibility.entries for r in e.reasons]
    assert sum('incomplete effort sweep' in r for r in reasons) == 2
    # Without the rule the same history recommends a holding effort.
    unrestricted = _decide(_fresh(tmp_path, 'unrestricted'), past)
    assert unrestricted.source == MEMORY and _efforts(unrestricted) == (20.0, 40.0)


def test_conflicting_negative_evidence_falls_back(tmp_path: Path) -> None:
    past = [*_past(1, 3, 20.0, 40.0), *_past(4, 1, 20.0, 40.0, outcome='failure')]
    result = _decide(tmp_path, past)
    assert result.source == BASELINE
    assert result.reasons[0].startswith('conflicting negative evidence')


def test_a_holding_effort_with_a_disabled_bound_is_rejected(tmp_path: Path) -> None:
    # Shipped 2.0.0: the holding effort keeps the baseline.
    result = _decide(tmp_path, _past(1, 3, 20.0, 40.0), config=V2)
    assert result.source == BASELINE
    assert result.eligibility is not None
    reasons = [r for e in result.eligibility.entries for r in e.reasons]
    assert sum('its bound is disabled' in r for r in reasons) == 3


def test_a_holding_effort_outside_its_range_is_rejected(tmp_path: Path) -> None:
    narrow = with_hold((20.0, 2.5), (35.0, 4.0))
    result = _decide(tmp_path, _past(1, 3, 20.0, 40.0), config=narrow)
    assert result.source == BASELINE
    assert result.eligibility is not None
    reasons = [r for e in result.eligibility.entries for r in e.reasons]
    assert sum('hold effort: 40 is outside [20, 35]' in r for r in reasons) == 3


def test_an_untested_combination_is_never_produced(tmp_path: Path) -> None:
    # Successes at (24, 30) and at (20, 40): never (24, 40) or a mixture.
    past = [*_past(1, 2, 24.0, 30.0), *_past(3, 2, 20.0, 40.0)]
    result = _decide(tmp_path, past)
    assert result.source == MEMORY and _efforts(result) in {(24.0, 30.0), (20.0, 40.0)}


def test_1_0_0_refuses_what_a_hold_bound_admits(tmp_path: Path) -> None:
    # The previous implementation: a different holding effort is outside the limits.
    result = _decide(tmp_path, _past(1, 3, 20.0, 40.0), config=SELECTION)
    assert result.source == BASELINE and 'outside the validated limits' in result.reasons[0]


# C05 controller -------------------------------------------------------------------------


def _memory_aware(
    name: str, tuple_: ParameterTuple | None, transport: FakeEffortTransport | None = None
) -> tuple[MemoryAwareTrial, list[float]]:
    the = rig(name, effort=transport or FakeEffortTransport())
    advice = Given(tuple_) if tuple_ is not None else Given(None, BASELINE, None)
    controller = MemoryAwareController(the.controller.with_config(FROZEN), Fixed(advice))
    trial = controller.run(
        TaskContext.from_mapping({'trial_id': 'trial-1', 'object_category': 'medium'})
    )
    return trial, [r.requested_effort for r in the.effort.requests]


def _grasp_effort(trial: MemoryAwareTrial) -> float:
    grasp = next(r for r in trial.record.results if r.request.operation.value == 'grasp')
    assert grasp.request.effort is not None
    return grasp.request.effort.value


@pytest.mark.parametrize(
    ('initial', 'hold', 'requested', 'sources'),
    [
        (20.0, 30.0, [30.0], ('baseline', 'baseline')),
        (22.0, 30.0, [30.0], ('memory', 'baseline')),
        (20.0, 40.0, [30.0, 40.0], ('baseline', 'memory')),
        (24.0, 40.0, [34.0, 40.0], ('memory', 'memory')),
        (20.0, 20.0, [], ('baseline', 'memory')),
    ],
)
def test_memory_sets_the_grasp_effort_and_the_target_of_the_hold_rule(
    initial: float, hold: float, requested: list[float], sources: tuple[str, str]
) -> None:
    frozen = baseline().parameters
    trial, efforts = _memory_aware(
        'franka_hand', replace(frozen, initial_effort=initial, hold_effort=hold)
    )
    assert _grasp_effort(trial) == initial
    assert efforts == requested  # through the adjustment path, at most max_step each
    assert trial.adaptive.final_effort == hold
    assert trial.adaptive.termination is Termination.WINDOW_ELAPSED
    record = trial.policy_record()
    assert record['schema'] == RECORD_SCHEMA == 'memory-aware-execution-record/2'
    authority = record['effort_authority']
    assert authority['initial_effort'] == {  # type: ignore[index]
        'baseline': 20.0,
        'executed': initial,
        'unit': 'N',
        'source': sources[0],
    }
    assert authority['hold_effort']['executed'] == hold  # type: ignore[index]
    assert authority['hold_effort']['source'] == sources[1]  # type: ignore[index]


@GRIPPERS
def test_the_selected_hold_is_reached_through_bounded_adjustments(name: str) -> None:
    frozen = baseline(name).parameters
    parameters = FROZEN.parameters(name, 'trajectory')
    hold = parameters.effort_max  # the farthest target the effort range allows
    trial, efforts = _memory_aware(name, replace(frozen, hold_effort=hold))
    adjustments = trial.adaptive.adjustments
    assert efforts and efforts[-1] == hold and trial.adaptive.final_effort == hold
    start = frozen.initial_effort
    assert start is not None
    steps = [b - a for a, b in zip([start, *efforts[:-1]], efforts, strict=True)]
    assert all(0 < s <= parameters.max_step + 1e-9 for s in steps)
    assert len(adjustments) <= parameters.max_adjustments
    adjusts = [d for d in trial.adaptive.decisions if d.kind == 'adjust']
    assert all(d.values['rule'] == 'contact_hold_effort' for d in adjusts)
    assert all(d.values['target'] == hold for d in adjusts)
    gaps = [b.monotonic - a.monotonic for a, b in itertools.pairwise(adjusts)]
    assert all(g >= parameters.min_interval_s - 1e-9 for g in gaps)
    assert all(r.request.unit == parameters.contact_effort.unit for r in adjustments)
    assert all(r.request.command_id == 'trial-1-grasp' for r in adjustments)  # the owning goal


def test_the_adjustment_budget_still_bounds_a_memory_target() -> None:
    frozen = baseline().parameters
    # 10 N toward a 40 N hold from a 16 N grasp needs 3 steps; the budget is 4.
    trial, efforts = _memory_aware(
        'franka_hand', replace(frozen, initial_effort=16.0, hold_effort=40.0)
    )
    assert efforts == [26.0, 36.0, 40.0]
    assert (
        len(trial.adaptive.adjustments)
        <= FROZEN.parameters('franka_hand', 'trajectory').max_adjustments
    )


def test_limits_budgets_deadlines_and_recovery_are_those_of_the_frozen_configuration() -> None:
    frozen = baseline().parameters
    the = rig('franka_hand')
    controller = MemoryAwareController(the.controller.with_config(FROZEN))
    config = controller._override(
        TaskContext('t', 'medium'), replace(frozen, initial_effort=24.0, hold_effort=40.0)
    )
    assert not isinstance(config, str)
    changed = config.parameters('franka_hand', 'trajectory')
    original = FROZEN.parameters('franka_hand', 'trajectory')
    for field in fields(AdaptiveParameters):
        if field.name not in INITIAL:
            assert getattr(changed, field.name) == getattr(original, field.name), field.name


def test_a_refused_hold_adjustment_is_never_sent_again() -> None:
    refusing = Refusing(Code.CONFLICT)
    trial, _ = _memory_aware(
        'franka_hand',
        replace(baseline().parameters, hold_effort=40.0),
        refusing,  # type: ignore[arg-type]
    )
    assert len(refusing.requests) == 1  # one request, never repeated
    assert trial.adaptive.final_effort == 20.0
    assert trial.adaptive.termination is Termination.WINDOW_ELAPSED
    assert any(d.kind == 'adjustment_refused' for d in trial.adaptive.decisions)
    assert operations(trial.adaptive).count('grasp') == 1  # no re-grasp


def test_an_unanswered_hold_adjustment_sends_no_second_command() -> None:
    silent = FakeEffortTransport(auto=False)
    trial, efforts = _memory_aware(
        'franka_hand', replace(baseline().parameters, hold_effort=40.0), silent
    )
    assert efforts == [30.0]  # one adjustment, then nothing
    assert trial.adaptive.termination is Termination.COMMUNICATION_FAILURE
    ops = operations(trial.adaptive)
    assert ops.count('grasp') == 1 and 'release' not in ops  # no release, retry or re-grasp
    assert ops[-1] == 'grasp'  # nothing was commanded after the unanswered adjustment


def test_a_hold_outside_the_frozen_effort_range_is_refused_by_the_layer() -> None:
    trial, efforts = _memory_aware('franka_hand', replace(baseline().parameters, hold_effort=45.0))
    assert trial.source == BASELINE and efforts == [30.0]
    assert 'hold_effort 45 outside the effort range' in str(trial.advice.record()['fallback'])


# Different from the previous implementation ------------------------------------------------


def test_the_revised_controller_behaves_differently_from_the_previous_one(tmp_path: Path) -> None:
    past = _past(1, 3, 20.0, 40.0)
    previous = _decide(_fresh(tmp_path, 'previous'), past, config=SELECTION)
    revised = _decide(_fresh(tmp_path, 'revised'), past)
    assert previous.source == BASELINE and revised.source == MEMORY
    before, _ = _memory_aware('franka_hand', None)
    after, _ = _memory_aware('franka_hand', revised.parameters)
    assert before.adaptive.final_effort == 30.0 and after.adaptive.final_effort == 40.0

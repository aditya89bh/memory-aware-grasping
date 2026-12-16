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
The holding-effort decision, selection 3.0.0 and policy 4 (06B step 3).

Past trials, hold sweeps and their statuses are SYNTHETIC fixtures: these
tests exercise the rule (``memory-hold/1``), its abstentions and its
merge with the initial-effort decision, not whether any level is right.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import replace
from pathlib import Path
from typing import Any

from grasping_control.application.memory_aware import MEMORY, MemoryAwareController
from grasping_control.application.recording import trial_record
from grasping_control.memory.advisor import MemoryAdvisor
from grasping_control.memory.context import ContextSource, ContextValue
from grasping_control.memory.eligibility_policy import (
    EligibilityPolicy,
    EligibilityPolicyError,
    HOLD_VERSION,
    load_eligibility_policy,
)
from grasping_control.memory.experience import Experience
from grasping_control.memory.hold import ABSTAINED, decide_hold, HoldDecision, RECOMMENDED
from grasping_control.memory.hold_evidence import HoldEvidenceIndex, HoldSweep, RULE
from grasping_control.memory.recommendation import BASELINE
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.selection_config import (
    load_selection_config,
    parse_selection_config,
    SCHEMA_3,
    SelectionConfig,
    SelectionConfigError,
)
from grasping_control.memory.sqlite_store import SqliteExperienceStore, StoredConfirmation
from grasping_control.memory.store import ExperienceFilter
from memory_fixtures import baseline, decision_time, FROZEN, query, trial
import pytest
from test_adaptive_controller import CONFIG, rig
from test_memory_aware_controller import _task
import yaml

V3_FILE = Path(CONFIG) / 'memory_selection_v3.yaml'
POLICY_FILE = Path(CONFIG) / 'memory_eligibility_hold.yaml'
V3 = load_selection_config(V3_FILE)
LEVELS = (20.0, 30.0, 40.0)
D = ContextSource.DECLARED
# Declared objects of the sweeps: three close to the fixture query, one far.
NEAR: tuple[dict[str, ContextValue], ...] = (
    {},
    {'friction': ContextValue(D, 0.52, '1', 'abs on silicone finger pads')},
    {'mass_kg': ContextValue(D, 0.26, 'kg')},
    {'grip_width_m': ContextValue(D, 0.041, 'm')},
)
FAR = {
    'shape': ContextValue(D, 'box'),
    'mass_kg': ContextValue(D, 1.5, 'kg'),
    'friction': ContextValue(D, 0.1, '1', 'steel'),
    'material': ContextValue(D, 'steel'),
    'grip_width_m': ContextValue(D, 0.09, 'm'),
}
Statuses = Sequence[str]  # one status per level


class Source:
    """A frozen-history stand-in: experiences stored 3 s after they finished."""

    def __init__(self, experiences: Sequence[Experience], sha256: str = 'a' * 64) -> None:
        """Hold ``experiences`` under the content digest ``sha256``."""
        self.experiences = list(experiences)
        self.sha256 = sha256

    def _stored(self, experience: Experience) -> float:
        assert experience.execution.finished_at is not None
        return experience.execution.finished_at + 3.0

    def find_as_of(
        self, selection: ExperienceFilter, stored_by: float
    ) -> Sequence[tuple[Experience, float]]:
        return [(e, self._stored(e)) for e in self.experiences if self._stored(e) <= stored_by]

    def count_stored_after(self, selection: ExperienceFilter, stored_after: float) -> int:
        return sum(1 for e in self.experiences if self._stored(e) > stored_after)

    def confirmations(
        self, trial_ref: str | None = None, stored_by: float | None = None
    ) -> list[StoredConfirmation]:
        return []


def _sweeps(
    plans: Sequence[tuple[Mapping[str, ContextValue], Statuses]],
    first: int = 1,
    gripper: str = 'franka_hand',
    levels: tuple[float, ...] = LEVELS,
    sha256: str = 'a' * 64,
) -> tuple[Source, HoldEvidenceIndex]:
    """Return a source and an index holding one sweep per (objects, statuses)."""
    experiences, sweeps, entries = [], {}, {}
    number = first
    for s, (objects, statuses) in enumerate(plans):
        sweep_id = f'hold-sweep-{s:020d}'
        sweeps[sweep_id] = HoldSweep(
            sweep_id, gripper, 20.0, {f'{v:g}': st for v, st in zip(levels, statuses, strict=True)}
        )
        for level, status in zip(levels, statuses, strict=True):
            experience = trial(number, gripper, dict(objects), hold_effort=level)
            number += 1
            experiences.append(experience)
            entries[experience.experience_id] = (sweep_id, level, status)
    index = HoldEvidenceIndex(
        RULE, {gripper: levels}, {gripper: frozenset({sha256})}, sweeps, entries, 'f' * 64
    )
    return Source(experiences, sha256), index


def _decide(
    plans: Sequence[tuple[Mapping[str, ContextValue], Statuses]],
    config: SelectionConfig = V3,
) -> HoldDecision:
    source, index = _sweeps(plans)
    return decide_hold([source], query(), baseline(), config, index)


OK = ('success', 'success', 'success')


def test_the_shipped_selection_3_0_0_enables_the_hold_rule() -> None:
    assert V3.schema == SCHEMA_3 and V3.version == '3.0.0' and V3.status == 'development'
    assert V3.hold is not None and V3.hold.to_dict() == {
        'method': 'lowest_sufficient_hold',
        'min_similarity': 0.75,
        'min_coverage': 0.70,
        'sweeps': 3,
        'min_sweeps': 2,
    }
    assert V3.bounds['hold_effort'].enabled
    assert V3.bounds['hold_effort'].ranges['franka_hand'].to_dict() == {
        'unit': 'N',
        'min': 20.0,
        'max': 40.0,
    }
    assert V3.bounds['hold_effort'].ranges['robotiq_2f85'].to_dict() == {
        'unit': 'N*m',
        'min': 2.5,
        'max': 4.5,
    }
    # Unchanged from 2.0.0: k, the gates and the initial-effort bound.
    v2 = load_selection_config(Path(CONFIG) / 'memory_selection_v2.yaml')
    assert (V3.k, dict(V3.eligibility)) == (v2.k, dict(v2.eligibility))
    assert V3.bounds['initial_effort'] == v2.bounds['initial_effort']


@pytest.mark.parametrize(
    ('change', 'message'),
    [
        (
            lambda d: d['constraints'].update(hold_effort={'enabled': False, 'evidence': 'x'}),
            'enables the hold_effort bound',
        ),
        (lambda d: d['hold_rule'].update(min_sweeps=4), 'min_sweeps <= sweeps'),
        (lambda d: d['hold_rule'].update(method='mean_hold'), 'hold_rule.method'),
        (lambda d: d['hold_rule'].update(sweeps=0), 'positive integer'),
        (lambda d: d['hold_rule'].update(extra=1), 'unknown keys'),
        (lambda d: d.pop('hold_rule'), 'must be a mapping'),
    ],
)
def test_a_malformed_schema_3_file_is_refused(
    change: Callable[[dict[str, Any]], object], message: str
) -> None:
    data = yaml.safe_load(V3_FILE.read_text())
    change(data)
    with pytest.raises(SelectionConfigError, match=message):
        parse_selection_config(data)


def test_the_shipped_policy_4_pins_selection_3_and_both_indexes() -> None:
    policy = load_eligibility_policy(POLICY_FILE)
    assert policy.version == HOLD_VERSION and policy.status == 'development'
    policy.check(V3)
    assert policy.quality is not None and policy.quality.rule == 'evidence-quality/2'
    assert policy.hold is not None and policy.hold.rule == RULE
    identity = policy.identity()
    assert identity['hold_evidence_sha256'] == policy.hold.sha256
    with pytest.raises(EligibilityPolicyError):
        policy.check(load_selection_config(Path(CONFIG) / 'memory_selection_v2.yaml'))


@pytest.mark.parametrize(
    ('section', 'value'),
    [
        ('quality', {'rule': 'evidence-quality/1'}),
        ('hold', {'rule': 'hold-evidence-quality/0'}),
        ('hold', {'sha256': '0' * 64}),
    ],
)
def test_policy_4_refuses_another_rule_or_digest(
    tmp_path: Path, section: str, value: dict[str, str]
) -> None:
    data = yaml.safe_load(POLICY_FILE.read_text())
    data['evidence'][section].update(value)
    for name in (
        'memory_evidence_quality_sim_supervised_v2.json',
        'memory_hold_evidence_sim_supervised_v1.json',
        'memory_evidence_quality_sim_supervised_v1.json',
    ):
        (tmp_path / name).write_bytes((Path(CONFIG) / name).read_bytes())
    (tmp_path / 'policy.yaml').write_text(yaml.safe_dump(data))
    with pytest.raises(EligibilityPolicyError):
        load_eligibility_policy(tmp_path / 'policy.yaml')


def test_the_lowest_level_sufficient_in_every_sweep_is_recommended() -> None:
    decision = _decide([(NEAR[0], OK), (NEAR[1], OK), (NEAR[2], OK)])
    assert decision.status == RECOMMENDED and decision.hold_effort == 20.0
    assert decision.changes and decision.baseline == 30.0 and decision.unit == 'N'
    assert len(decision.consulted) == 3
    assert decision.levels == {
        20.0: 'sufficient in all 3 sweeps',
        30.0: 'sufficient in all 3 sweeps',
        40.0: 'sufficient in all 3 sweeps',
    }


def test_a_failure_in_any_consulted_sweep_vetoes_the_level() -> None:
    plans = [(NEAR[0], OK), (NEAR[1], ('failure', 'success', 'success')), (NEAR[2], OK)]
    decision = _decide(plans)
    assert decision.recommended and decision.hold_effort == 30.0
    assert not decision.changes  # memory confirms the baseline: nothing changes
    assert decision.levels is not None
    assert decision.levels[20.0] == 'vetoed: failure in 1 of 3 sweeps'


def test_a_failure_may_raise_the_hold_above_the_baseline() -> None:
    raise_ = ('failure', 'failure', 'success')
    decision = _decide([(NEAR[0], OK), (NEAR[1], raise_), (NEAR[2], OK)])
    assert decision.recommended and decision.hold_effort == 40.0 and decision.changes


def test_no_level_sufficient_everywhere_abstains() -> None:
    decision = _decide([(NEAR[0], OK), (NEAR[1], ('failure',) * 3)])
    assert decision.status == ABSTAINED and decision.hold_effort is None
    assert decision.reasons == ('no holding effort succeeded in every consulted sweep',)


def test_fewer_than_min_sweeps_abstains() -> None:
    decision = _decide([(NEAR[0], OK)])
    assert decision.status == ABSTAINED
    assert decision.reasons == ('1 complete hold sweep(s) within the gates; 2 required',)


def test_only_the_nearest_sweeps_are_consulted() -> None:
    # The box (similarity 0.85) is the fourth nearest: its failure is not consulted.
    box = {'shape': ContextValue(D, 'box')}
    plans = [(box, ('failure', 'success', 'success')), (NEAR[0], OK), (NEAR[1], OK), (NEAR[2], OK)]
    decision = _decide(plans)
    assert [round(s.similarity, 3) for s in decision.consulted] == [1.0, 0.993, 0.99]
    assert 'hold-sweep-00000000000000000000' not in {s.sweep_id for s in decision.consulted}
    assert decision.hold_effort == 20.0
    # Among two near sweeps, the box is consulted and its failure vetoes 20 N.
    assert _decide(plans[:2]).hold_effort == 30.0


def test_a_dissimilar_sweep_is_never_consulted() -> None:
    decision = _decide([(NEAR[0], OK), (FAR, OK)])
    assert decision.status == ABSTAINED and len(decision.consulted) == 1


@pytest.mark.parametrize('status', ['not_at_target', 'invalid_evaluation', 'not_stored'])
def test_an_incomplete_sweep_is_not_hold_evidence(status: str) -> None:
    decision = _decide([(NEAR[0], OK), (NEAR[1], ('success', status, 'success')), (NEAR[2], OK)])
    assert len(decision.consulted) == 2 and decision.hold_effort == 20.0
    assert all(s.sweep_id != 'hold-sweep-00000000000000000001' for s in decision.consulted)


def test_an_experience_absent_from_the_index_never_counts() -> None:
    source, index = _sweeps([(NEAR[0], OK), (NEAR[1], OK)])
    unindexed = trial(99, 'franka_hand', hold_effort=20.0)
    source.experiences.append(unindexed)
    decision = decide_hold([source], query(), baseline(), V3, index)
    assert decision.considered == 6 and len(decision.consulted) == 2


def test_a_history_the_index_does_not_name_is_refused() -> None:
    source, index = _sweeps([(NEAR[0], OK), (NEAR[1], OK)])
    other = Source(source.experiences, 'b' * 64)
    decision = decide_hold([other], query(), baseline(), V3, index)
    assert decision.status == ABSTAINED
    assert decision.reasons[0].startswith('hold sources not named by the hold index')
    assert decide_hold([], query(), baseline(), V3, index).status == ABSTAINED


def test_the_decision_sees_only_what_was_stored_before_it() -> None:
    source, index = _sweeps([(NEAR[0], OK), (NEAR[1], OK)])
    early = replace(query(), decision_time=decision_time() - 400 * 86400.0)
    decision = decide_hold([source], early, baseline(), V3, index)
    assert decision.status == ABSTAINED and decision.considered == 0


def test_a_level_outside_the_bound_abstains() -> None:
    data = yaml.safe_load(V3_FILE.read_text())
    data['constraints']['hold_effort']['ranges']['franka_hand']['min'] = 25.0
    narrow = parse_selection_config(data)
    decision = _decide([(NEAR[0], OK), (NEAR[1], OK)], narrow)
    assert decision.status == ABSTAINED
    assert decision.reasons == ('20 N is outside [25, 40]',)


def test_a_configuration_without_a_hold_rule_abstains() -> None:
    v2 = load_selection_config(Path(CONFIG) / 'memory_selection_v2.yaml')
    decision = _decide([(NEAR[0], OK), (NEAR[1], OK)], v2)
    assert decision.status == ABSTAINED
    assert decision.reasons == ('the selection configuration declares no holding-effort rule',)


def test_the_robotiq_hold_is_decided_in_its_native_unit() -> None:
    source, index = _sweeps(
        [(NEAR[0], OK), (NEAR[1], OK)], gripper='robotiq_2f85', levels=(2.5, 3.5, 4.5)
    )
    gripper = 'robotiq_2f85'
    decision = decide_hold([source], query(gripper), baseline(gripper), V3, index)
    assert decision.recommended and decision.hold_effort == 2.5 and decision.unit == 'N*m'


def _advisor(
    tmp_path: Path, source: Source, index: HoldEvidenceIndex, logged: bool = False
) -> MemoryAdvisor:
    policy = EligibilityPolicy(
        HOLD_VERSION,
        'development',
        V3.version,
        V3.sha256,
        ('evaluator-retention/2',),
        hold=index,
    )
    store = SqliteExperienceStore(tmp_path / 'memory.db')
    return MemoryAdvisor(
        store,
        V3,
        FROZEN,
        'franka_hand',
        'trajectory',
        clock=lambda: decision_time(),
        policy=policy,
        hold_sources=[source],
        log=store if logged else None,
    )


def test_the_advisor_merges_the_hold_with_the_baseline_initial_effort(tmp_path: Path) -> None:
    source, index = _sweeps([(NEAR[0], OK), (NEAR[1], OK)])
    advisor = _advisor(tmp_path, source, index)
    advice = advisor.advise(_task())
    assert advice.recommendation.source == BASELINE  # no initial-effort evidence
    assert advice.hold is not None and advice.hold.hold_effort == 20.0
    assert advice.source == MEMORY
    assert advice.parameters == replace(baseline().parameters, hold_effort=20.0)
    record = advice.record()
    assert record['effort_sources'] == {'initial_effort': 'baseline', 'hold_effort': 'memory'}
    assert record['source'] == MEMORY and record['initial_decision_source'] == BASELINE
    assert record['hold']['status'] == RECOMMENDED  # type: ignore[index]


def test_an_abstaining_hold_with_no_initial_evidence_is_the_baseline(tmp_path: Path) -> None:
    source, index = _sweeps([(NEAR[0], OK)])
    advice = _advisor(tmp_path, source, index).advise(_task())
    assert advice.source == BASELINE and advice.parameters is None
    assert advice.record()['effort_sources'] == {
        'initial_effort': 'baseline',
        'hold_effort': 'baseline',
    }


def test_a_hold_rule_without_a_hold_index_is_a_programming_error(tmp_path: Path) -> None:
    advisor = _advisor(tmp_path, *_sweeps([(NEAR[0], OK)]))
    assert advisor.policy is not None
    advisor.policy = replace(advisor.policy, hold=None)
    with pytest.raises(ValueError, match='hold index'):
        advisor.advise(_task())


def test_the_controller_runs_the_memory_hold(tmp_path: Path) -> None:
    source, index = _sweeps([(NEAR[0], OK), (NEAR[1], OK)])
    the = rig('franka_hand')
    controller = MemoryAwareController(
        the.controller.with_config(FROZEN), _advisor(tmp_path, source, index)
    )
    result = controller.run(_task())
    assert result.source == MEMORY
    assert result.adaptive.final_effort == 20.0
    authority = result.efforts
    assert authority['initial_effort']['source'] == 'baseline'
    assert authority['hold_effort'] == {
        'baseline': 30.0,
        'executed': 20.0,
        'unit': 'N',
        'source': 'memory',
    }


def test_a_memory_hold_trial_is_linked_to_its_recorded_decision(tmp_path: Path) -> None:
    source, index = _sweeps([(NEAR[0], OK), (NEAR[1], OK)])
    advisor = _advisor(tmp_path, source, index, logged=True)
    controller = MemoryAwareController(rig('franka_hand').controller.with_config(FROZEN), advisor)
    record = trial_record(controller.run(_task()))
    assert isinstance(advisor.log, SqliteExperienceStore)
    report = ExperienceRecorder(advisor.log).record(record)
    assert report.status == 'inserted' and report.decision_linked, report.reason
    (stored,) = advisor.log.decisions()
    assert stored.execution is not None and stored.execution['parameter_source'] == MEMORY

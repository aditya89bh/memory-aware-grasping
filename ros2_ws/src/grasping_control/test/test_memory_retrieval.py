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
Memory retrieval through the store (05A C13).

Trials are real adaptive and conventional runs on the kinematic rigs, with
declarations made through the task inputs, recorded and converted by the
application. History is the store as of each decision. No confirmation
and no evaluator data is involved.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Any

from experience_fixtures import historical_database, METADATA, SIMULATION
from grasping_control.application.recording import trial_record
from grasping_control.application.selection import TaskContext
from grasping_control.memory.compatibility import CompatibilityRules
from grasping_control.memory.context import (
    ContextSource,
    ContextValue,
    environment_context,
    object_context,
)
from grasping_control.memory.conversion import convert
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import finished_by, history_as_of
from grasping_control.memory.retrieval import RetrievalResult, retrieve
from grasping_control.memory.scoring import GraspQuery, QueryError
from grasping_control.memory.selection_config import (
    load_selection_config,
    parse_selection_config,
    SelectionConfig,
)
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
import pytest
from test_adaptive_controller import _adaptive
from test_grasp_policy import _conventional
import yaml

CONFIG_PATH = Path(__file__).resolve().parents[1] / 'config/memory_selection.yaml'
CONFIG = load_selection_config(CONFIG_PATH)
D = ContextSource.DECLARED


def _declared(mass: float, grip: float = 0.04) -> dict[str, Any]:
    return {
        'object_category': 'medium',
        'object': {
            'shape': {'value': 'cylinder', 'unit': ''},
            'grip_width_m': {'value': grip, 'unit': 'm'},
            'mass_kg': {'value': mass, 'unit': 'kg'},
        },
        'environment': {
            'expected_load_n': {'value': 10.0, 'unit': 'N'},
            'expected_load_direction': {'value': 'down', 'unit': ''},
        },
    }


def _trial(gripper: str, mass: float, number: int, policy: str = 'adaptive') -> Experience:
    task = {'trial_id': f'trial-{gripper}-{number}', **_declared(mass)}
    if policy == 'adaptive':
        trial: Any = _adaptive(gripper).run(**task)
    else:
        trial = _conventional().run(TaskContext.from_mapping(task))
    return convert(trial_record(trial, METADATA), SIMULATION)


def _query(experience: Experience, decision_time: float, mass: float = 0.25) -> GraspQuery:
    return GraspQuery(
        experience.hardware,
        object_context(
            category=ContextValue(D, 'medium'),
            shape=ContextValue(D, 'cylinder'),
            grip_width_m=ContextValue(D, 0.04, 'm'),
            mass_kg=ContextValue(D, mass, 'kg'),
        ),
        environment_context(
            expected_load_n=ContextValue(D, 10.0, 'N'),
            expected_load_direction=ContextValue(D, 'down'),
        ),
        decision_time,
    )


class Clock:
    """A settable wall clock for the store."""

    def __init__(self, now: float) -> None:
        """Start at ``now``."""
        self.now = now

    def __call__(self) -> float:
        """Return the current time."""
        return self.now


def _retrieve(
    store: SqliteExperienceStore,
    query: GraspQuery,
    config: SelectionConfig = CONFIG,
    rules: CompatibilityRules | None = None,
) -> RetrievalResult:
    history = history_as_of(store, query.decision_time, current_trial_ref=query.trial_ref)
    return retrieve(query, history, config, rules)


def _ids(result: RetrievalResult) -> list[str]:
    return [r.experience_id for r in result.retrieved]


def _after(trials: dict[str, Experience]) -> float:
    """Return a decision time after every trial finished and was stored."""
    return max(finished_by(e) for e in trials.values()) + 10.0


@pytest.fixture(scope='module')
def trials() -> dict[str, Experience]:
    return {
        'franka_25': _trial('franka_hand', 0.25, 1),
        'franka_30': _trial('franka_hand', 0.30, 2),
        'franka_conventional_25': _trial('franka_hand', 0.25, 3, 'conventional'),
        'robotiq_25': _trial('robotiq_2f85', 0.25, 4),
    }


@pytest.fixture
def store(tmp_path: Path, trials: dict[str, Experience]) -> SqliteExperienceStore:
    last = max(finished_by(e) for e in trials.values())
    clock = Clock(last + 1.0)
    store = SqliteExperienceStore(tmp_path / 'memory.db', clock=clock)
    for experience in trials.values():
        store.insert(experience)
    return store


# -- compatibility and policy -------------------------------------------------------


def test_only_the_same_gripper_is_retrieved_with_both_policies(
    store: SqliteExperienceStore, trials: dict[str, Experience]
) -> None:
    query = _query(trials['franka_25'], _after(trials))
    result = _retrieve(store, query)
    assert set(_ids(result)) == {
        trials[k].experience_id for k in ('franka_25', 'franka_30', 'franka_conventional_25')
    }
    (rejected,) = result.rejected
    assert rejected.experience_id == trials['robotiq_25'].experience_id
    robotiq = _retrieve(store, _query(trials['robotiq_25'], query.decision_time))
    assert _ids(robotiq) == [trials['robotiq_25'].experience_id]


def test_policy_acceptance_filters_without_changing_scores(
    store: SqliteExperienceStore, trials: dict[str, Experience]
) -> None:
    query = _query(trials['franka_25'], _after(trials))
    every = {r.experience_id: r.score for r in _retrieve(store, query).retrieved}
    rules = CompatibilityRules(accepted_policies=('adaptive',))
    adaptive = {r.experience_id: r.score for r in _retrieve(store, query, rules=rules).retrieved}
    assert trials['franka_conventional_25'].experience_id not in adaptive
    assert all(every[i] == s for i, s in adaptive.items())


def test_incompatible_and_superseded_calibrations_are_rejected(
    store: SqliteExperienceStore, trials: dict[str, Experience]
) -> None:
    query = _query(trials['franka_25'], _after(trials))
    other = replace(query, hardware=replace(query.hardware, sensing_calibration='cal-v2'))
    result = _retrieve(store, other)
    # Adaptive trials used calibration v1; the conventional trial made no sensing decision.
    assert _ids(result) == [trials['franka_conventional_25'].experience_id]
    assert all(
        any('sensing calibration' in reason for reason in r.reasons)
        for r in result.rejected
        if r.experience_id != trials['robotiq_25'].experience_id
    )
    superseded = CompatibilityRules(superseded_calibrations=('sensing-calibration-v1',))
    result = _retrieve(store, query, rules=superseded)
    assert _ids(result) == [trials['franka_conventional_25'].experience_id]


# -- similarity, missing information and scales -------------------------------------


def test_closer_declarations_rank_first(
    store: SqliteExperienceStore, trials: dict[str, Experience]
) -> None:
    query = _query(trials['franka_25'], _after(trials), mass=0.30)
    result = _retrieve(store, query)
    assert _ids(result)[0] == trials['franka_30'].experience_id
    # Every compared attribute agrees; friction and material (25 %) were never declared.
    assert result.retrieved[0].score.score == pytest.approx(0.75)
    assert result.retrieved[0].score.coverage == pytest.approx(0.75)
    assert set(result.retrieved[0].score.missing) == {'friction', 'material'}


def test_undeclared_history_has_low_coverage(tmp_path: Path) -> None:
    path = historical_database(tmp_path / 'history.db')
    with SqliteExperienceStore(path) as store:
        experiences = store.find_as_of(ExperienceFilter(), float('inf'))
        franka = next(e for e, _ in experiences if e.hardware.gripper_id == 'franka_hand')
        decision = max(max(finished_by(e), t) for e, t in experiences) + 1.0
        query = GraspQuery(
            franka.hardware,
            object_context(category=ContextValue(D, 'small'), mass_kg=ContextValue(D, 0.25, 'kg')),
            environment_context(),
            decision,
        )
        result = _retrieve(store, query)
    assert result.retrieved, 'the migrated Franka history is compatible'
    assert all(r.trial.experience.hardware.gripper_id == 'franka_hand' for r in result.retrieved)
    # Version 1 recorded only the category of these attributes: coverage at most 5 %.
    assert all(r.score.coverage <= 0.05 + 1e-12 for r in result.retrieved)
    assert all('mass_kg' in r.score.missing for r in result.retrieved)


def test_the_numerical_scales_come_from_the_configuration(
    store: SqliteExperienceStore, trials: dict[str, Experience]
) -> None:
    data: Any = yaml.safe_load(CONFIG_PATH.read_text(encoding='utf-8'))
    data['similarity']['attributes']['mass_kg']['scale'] = 0.1
    narrow = parse_selection_config(data)
    query = _query(trials['franka_25'], _after(trials), mass=0.30)

    def mass(result: RetrievalResult, key: str) -> float:
        ranked = next(r for r in result.retrieved if r.experience_id == trials[key].experience_id)
        return next(c.similarity for c in ranked.score.components if c.attribute == 'mass_kg')

    assert mass(_retrieve(store, query), 'franka_25') == pytest.approx(0.75)
    assert mass(_retrieve(store, query, narrow), 'franka_25') == pytest.approx(0.5)


# -- determinism and time -----------------------------------------------------------


def test_retrieval_is_deterministic_across_sessions(
    tmp_path: Path, store: SqliteExperienceStore, trials: dict[str, Experience]
) -> None:
    query = _query(trials['franka_25'], _after(trials))
    first = _retrieve(store, query).to_dict()
    store.close()
    with SqliteExperienceStore(tmp_path / 'memory.db') as again:
        assert _retrieve(again, query).to_dict() == first
        assert _retrieve(again, query).to_dict() == first


def test_later_experiences_are_invisible_to_an_earlier_decision(
    tmp_path: Path, trials: dict[str, Experience]
) -> None:
    clock = Clock(finished_by(trials['franka_25']) + 1.0)
    with SqliteExperienceStore(tmp_path / 'time.db', clock=clock) as store:
        store.insert(trials['franka_25'])
        decision = clock.now + 5.0
        clock.now = max(finished_by(e) for e in trials.values()) + 100.0
        store.insert(trials['franka_30'])
        early = _retrieve(store, _query(trials['franka_25'], decision, mass=0.30))
        late = _retrieve(store, _query(trials['franka_25'], clock.now + 1.0, mass=0.30))
    assert _ids(early) == [trials['franka_25'].experience_id]
    assert early.history.excluded == {'stored_after_decision': 1}
    assert _ids(late)[0] == trials['franka_30'].experience_id


def test_the_query_trial_is_excluded_from_its_own_retrieval(
    store: SqliteExperienceStore, trials: dict[str, Experience]
) -> None:
    current = trials['franka_30']
    query = replace(_query(current, _after(trials)), trial_ref=current.trial_ref)
    result = _retrieve(store, query)
    assert current.experience_id not in _ids(result)
    assert result.history.excluded == {'current_trial': 1}


# -- the present grasp's contact aperture -------------------------------------------


def test_the_present_contact_aperture_cannot_enter_a_query(
    trials: dict[str, Experience],
) -> None:
    # Measured during the present trial, so not available to choose its initial parameters.
    present = trials['franka_25']
    aperture = present.object_context.get('contact_aperture_m')
    assert aperture.available
    with pytest.raises(QueryError, match='during the grasp'):
        GraspQuery(
            present.hardware,
            object_context(contact_aperture_m=aperture),
            environment_context(),
            present.recorded_at,
        )


def test_past_contact_apertures_do_not_move_the_ranking(
    store: SqliteExperienceStore, trials: dict[str, Experience], tmp_path: Path
) -> None:
    query = _query(trials['franka_25'], _after(trials))
    baseline = [(r.experience_id, r.score.score) for r in _retrieve(store, query).retrieved]
    clock = Clock(_after(trials))
    with SqliteExperienceStore(tmp_path / 'apertures.db', clock=clock) as other:
        for experience in trials.values():
            objects = dict(experience.object_context.attributes)
            objects['contact_aperture_m'] = ContextValue(
                ContextSource.ESTIMATED, 0.001, 'm', 'altered aperture (test)'
            )
            other.insert(replace(experience, object_context=object_context(**objects)))
        altered = [(r.experience_id, r.score.score) for r in _retrieve(other, query).retrieved]
    assert altered == baseline

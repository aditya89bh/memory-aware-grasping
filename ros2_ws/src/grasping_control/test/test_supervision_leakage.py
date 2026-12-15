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
Leakage of offline supervision into decisions (05E C05, ADR 0006).

Each test names the leak it excludes:

1. a current-trial label cannot influence the current decision;
2. future outcomes (labels generated or stored later, trials finished
   later) cannot enter the history;
3. validation and reserved trials cannot enter the collection;
4. evaluator-only attributes cannot become features;
5. runtime code reads no evaluator file, topic or labelling module;
6. evaluation does not modify a frozen history;
7. UNKNOWN is preserved as the application's outcome.

The labels are fixtures built by the test (memory_fixtures.supervisory),
not evaluator results.
"""

from __future__ import annotations

import ast
from dataclasses import replace
import json
from pathlib import Path

from grasping_control.application.collection import CollectionError, load_collection_config
from grasping_control.memory import freeze
from grasping_control.memory.context import ENVIRONMENT_ATTRIBUTES, OBJECT_ATTRIBUTES
from grasping_control.memory.evidence import OutcomeLabel
from grasping_control.memory.history import finished_by, history_as_of, HistoryError
from grasping_control.memory.outcome import ADMISSIBLE, resolve
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
from grasping_control.memory.supervision import SupervisionError
from grasping_simulation.experimental_scenarios import load_scenarios, V2_FILE
from memory_fixtures import supervisory, trial
from offline_tools import labelling
import pytest
from test_adaptive_controller import CONFIG

PACKAGE = Path(__file__).resolve().parents[1] / 'grasping_control'
FIRST, SECOND = trial(1), trial(2)
DECISION = finished_by(SECOND) + 600.0
# What the evaluator measures or knows (criterion v2 rows, headless contacts).
EVALUATOR_ONLY = (
    'classification',
    'measurements',
    'criteria',
    'object_name',
    'grasp_displacement_m',
    'load_displacement_m',
    'removal_displacement_m',
    'placement_error_m',
    'object_pose',
    'object_odometry',
    'contact_force_n',
    'reference_classification',
    'supervisory_outcome',
)


class Clock:
    """A settable wall clock for the store."""

    def __init__(self, now: float) -> None:
        """Start at ``now``."""
        self.now = now

    def __call__(self) -> float:
        """Return the current time."""
        return self.now


@pytest.fixture
def clock() -> Clock:
    return Clock(finished_by(SECOND) + 10.0)


@pytest.fixture
def store(tmp_path: Path, clock: Clock) -> SqliteExperienceStore:
    store = SqliteExperienceStore(tmp_path / 'experience.sqlite', clock=clock)
    store.insert(FIRST)
    store.insert(SECOND)
    return store


def _labelled(snapshot: object) -> dict[str, str]:
    return {
        t.experience.experience_id: t.supervision.label_id
        for t in snapshot.trials  # type: ignore[attr-defined]
        if t.supervision is not None
    }


# 1. Current trial ------------------------------------------------------------


def test_the_current_trials_label_never_reaches_its_decision(
    store: SqliteExperienceStore,
) -> None:
    for experience in (FIRST, SECOND):
        store.submit_supervisory_label(supervisory(experience, generated_at=DECISION - 60.0))
    snapshot = history_as_of(store, DECISION, None, SECOND.trial_ref, supervised=True)
    assert [t.experience.experience_id for t in snapshot.trials] == [FIRST.experience_id]
    assert list(_labelled(snapshot)) == [FIRST.experience_id]
    assert snapshot.excluded == {'current_trial': 1}
    assert snapshot.to_dict()['supervisory_label_ids'] == list(_labelled(snapshot).values())


def test_a_label_naming_another_trial_is_not_attached(tmp_path: Path) -> None:
    # A label is attached only to the experience and trial it names.
    with SqliteExperienceStore(tmp_path / 'e.sqlite') as store:
        store.insert(FIRST)
        with pytest.raises(SupervisionError, match='trial'):
            mislabelled = supervisory(FIRST)
            store.submit_supervisory_label(replace(mislabelled, trial_ref=SECOND.trial_ref))


# 2. Future outcomes ---------------------------------------------------------


def test_a_label_generated_after_the_decision_is_future(store: SqliteExperienceStore) -> None:
    store.submit_supervisory_label(supervisory(FIRST, generated_at=DECISION + 1.0))
    snapshot = history_as_of(store, DECISION, supervised=True)
    assert _labelled(snapshot) == {} and snapshot.future_labels == 1


def test_a_label_stored_after_the_decision_is_future(
    store: SqliteExperienceStore, clock: Clock
) -> None:
    clock.now = DECISION + 5.0
    store.submit_supervisory_label(supervisory(FIRST, generated_at=DECISION - 1.0))
    assert _labelled(history_as_of(store, DECISION, supervised=True)) == {}
    later = history_as_of(store, DECISION + 5.0, supervised=True)
    assert list(_labelled(later)) == [FIRST.experience_id]


def test_a_label_of_a_trial_finished_after_the_decision_is_not_history(
    store: SqliteExperienceStore,
) -> None:
    store.submit_supervisory_label(supervisory(SECOND, generated_at=DECISION - 1.0))
    early = finished_by(FIRST) + 1.0  # SECOND has not finished
    snapshot = history_as_of(store, early, supervised=True)
    assert SECOND.experience_id not in _labelled(snapshot)


def test_labels_are_read_only_when_the_policy_asks(store: SqliteExperienceStore) -> None:
    store.submit_supervisory_label(supervisory(FIRST, generated_at=DECISION - 1.0))
    plain = history_as_of(store, DECISION)
    assert _labelled(plain) == {} and 'supervised' not in plain.to_dict()

    class Unsupervised:
        find_as_of = store.find_as_of
        count_stored_after = store.count_stored_after
        confirmations = store.confirmations

    with pytest.raises(HistoryError, match='supervisory labels'):
        history_as_of(Unsupervised(), DECISION, supervised=True)


# 3. Validation and reserved trials --------------------------------------------


def test_validation_and_reserved_trials_cannot_be_labelled_into_a_history(
    tmp_path: Path,
) -> None:
    scenarios = load_scenarios(V2_FILE)
    development = {s.object_name for s in scenarios.scenarios('development')}
    held_out = scenarios.scenarios('validation') + scenarios.scenarios(
        'reserved_evaluation', allow_reserved=True
    )
    assert held_out and not development & {s.object_name for s in held_out}
    planned = {f'v2-dev-{n}': name for n, name in enumerate(sorted(development))}
    expected = labelling.Expectation('franka_hand', '0' * 64, planned, {})
    with SqliteExperienceStore(tmp_path / 'e.sqlite'):
        pass
    held_out_objects = sorted({s.object_name for s in held_out})
    records = [{'trial_id': f'held-out-{name}'} for name in held_out_objects]
    evaluations = [
        {'trial_id': r['trial_id'], 'source': 'evaluator:ros2', 'classification': 'retained'}
        for r in records
    ]
    report = labelling.label_trials(tmp_path / 'e.sqlite', records, evaluations, expected)
    assert report.rejections == {'trial not planned by the collection': len(records)}


def test_every_collection_config_draws_from_the_development_split(tmp_path: Path) -> None:
    configs = sorted(Path(CONFIG).glob('experience_collection*.yaml'))
    assert configs
    for path in configs:
        assert load_collection_config(path).split == 'development', path
        altered = tmp_path / path.name
        altered.write_text(
            path.read_text().replace('split: development', 'split: validation'), 'utf-8'
        )
        with pytest.raises(CollectionError, match='development split'):
            load_collection_config(altered)


# 4. Evaluator-only attributes -------------------------------------------------


def test_no_evaluator_attribute_is_a_context_or_retrieval_feature() -> None:
    features = set(OBJECT_ATTRIBUTES) | set(ENVIRONMENT_ATTRIBUTES)
    assert not features & set(EVALUATOR_ONLY)
    for name in ('memory_selection.yaml', 'memory_selection_sim_supervised.yaml'):
        path = Path(CONFIG) / name
        if not path.exists():
            continue
        text = path.read_text(encoding='utf-8')
        for attribute in EVALUATOR_ONLY:
            assert f'{attribute}:' not in text, (name, attribute)


def test_a_label_carries_no_evaluator_measurement() -> None:
    label = supervisory(FIRST, 'lost_during_load')
    assert set(label.provenance) <= {
        'labelling_config_version',
        'labelling_config_sha256',
        'collection_config_sha256',
        'software_revision',
    }
    with pytest.raises(SupervisionError, match='provenance'):
        replace(label, provenance={'measurements': '{"contact_force_n": 3}'})


def test_labelling_leaves_the_experience_and_its_features_unchanged(
    store: SqliteExperienceStore,
) -> None:
    def stored() -> str:
        experience = store.get(FIRST.experience_id)
        assert experience is not None
        return json.dumps(experience.to_dict(), sort_keys=True)

    before = stored()
    store.submit_supervisory_label(supervisory(FIRST, 'lost_during_grasp'))
    assert stored() == before


# 5. Runtime code ----------------------------------------------------------------

# ros_testing is a test helper. The labelling pipeline, the one reader of
# evaluator files, is outside the package (benchmarks/experience_collection).
OFFLINE = {'ros_testing.py'}
FORBIDDEN_TEXT = ('evaluation_v2', 'load.jsonl', '/evaluator', 'evaluator:ros2')
FORBIDDEN_IMPORTS = ('grasping_simulation', 'benchmarks', 'labelling', 'offline_labelling')


def _code_strings(tree: ast.AST) -> list[str]:
    docstrings = {
        id(node.body[0].value)
        for node in ast.walk(tree)
        if isinstance(node, (ast.Module, ast.FunctionDef, ast.ClassDef, ast.AsyncFunctionDef))
        and node.body
        and isinstance(node.body[0], ast.Expr)
        and isinstance(node.body[0].value, ast.Constant)
    }
    return [
        node.value
        for node in ast.walk(tree)
        if isinstance(node, ast.Constant)
        and isinstance(node.value, str)
        and id(node) not in docstrings
    ]


def test_runtime_code_reads_no_evaluator_file_topic_or_label_pipeline() -> None:
    checked = 0
    for path in sorted(PACKAGE.rglob('*.py')):
        relative = path.relative_to(PACKAGE).as_posix()
        if relative in OFFLINE:
            continue
        tree = ast.parse(path.read_text(encoding='utf-8'))
        for text in _code_strings(tree):
            assert not any(f in text for f in FORBIDDEN_TEXT), (relative, text)
        for node in ast.walk(tree):
            names = (
                [a.name for a in node.names]
                if isinstance(node, ast.Import)
                else [node.module or '']
                if isinstance(node, ast.ImportFrom)
                else []
            )
            for name in names:
                assert not name.startswith(FORBIDDEN_IMPORTS), (relative, name)
        checked += 1
    assert checked > 50


# 6. Frozen history -------------------------------------------------------------


def test_evaluation_never_modifies_a_frozen_history(
    store: SqliteExperienceStore, tmp_path: Path
) -> None:
    store.submit_supervisory_label(supervisory(FIRST, generated_at=DECISION - 1.0))
    store.close()
    database = tmp_path / 'experience.sqlite'
    freeze.freeze(database, {'collection': 'test'}, {'commit': 'test'})
    digest = freeze.file_sha256(database)
    with pytest.raises(labelling.LabellingError, match='frozen'):
        labelling.label_trials(
            database, [], [], labelling.Expectation('franka_hand', '0' * 64, {}, {})
        )
    frozen = freeze.open_frozen(database)
    try:
        assert len(frozen.supervisory_labels(DECISION)) == 1
        with pytest.raises(freeze.FrozenHistoryError):
            frozen.submit_supervisory_label(supervisory(SECOND))
        snapshot = history_as_of(frozen, DECISION, supervised=True)
        assert list(_labelled(snapshot)) == [FIRST.experience_id]
    finally:
        frozen.close()
    assert freeze.file_sha256(database) == digest


# 7. UNKNOWN -------------------------------------------------------------------


def test_unknown_stays_the_application_outcome(store: SqliteExperienceStore) -> None:
    assert FIRST.outcome.label is OutcomeLabel.UNKNOWN
    store.submit_supervisory_label(supervisory(FIRST, 'retained', DECISION - 1.0))
    (stored,) = store.find(ExperienceFilter(outcome_label='unknown', limit=1))
    assert stored.outcome.label is OutcomeLabel.UNKNOWN
    assert store.count(ExperienceFilter(outcome_label='success')) == 0
    snapshot = history_as_of(store, DECISION, supervised=True)
    first = next(t for t in snapshot.trials if t.experience.experience_id == FIRST.experience_id)
    assert first.supervision is not None and first.supervision.application_outcome == 'unknown'
    # Under the confirmation-only policy the label is no evidence at all.
    assert first.resolution == resolve(first.experience, ())
    assert first.resolution.evidence_class not in ADMISSIBLE

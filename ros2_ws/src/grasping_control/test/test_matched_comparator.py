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

"""The matched fixed-parameter comparator (05B C15), on SYNTHETIC fixtures."""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

from grasping_control.memory import matched
from grasping_control.memory.confirmation import Confirmation
from grasping_control.memory.evidence_quality import EvidenceQualityIndex, load_evidence_quality
from grasping_control.memory.experience import Experience
from memory_fixtures import confirmed, FAILURE, SUCCESS, supervisory, trial
import pytest
from test_memory_recommendation import _store

GRID = (16.0, 18.0, 20.0, 22.0, 24.0)
BASELINE = 20.0


def _history(
    plan: Sequence[tuple[float, Sequence[object]]], gripper: str = 'franka_hand'
) -> tuple[list[Experience], list[Confirmation]]:
    """Return trials at the planned efforts with their confirmations (None: unconfirmed)."""
    experiences: list[Experience] = []
    confirmations: list[Confirmation] = []
    number = 0
    for effort, outcomes in plan:
        for outcome in outcomes:
            number += 1
            experience = trial(number, gripper, effort=effort)
            experiences.append(experience)
            if outcome is not None:
                confirmations.extend(confirmed(experience, outcome))  # type: ignore[arg-type]
    return experiences, confirmations


def _choose(plan: Sequence[tuple[float, Sequence[object]]]) -> matched.MatchedChoice:
    experiences, confirmations = _history(plan)
    return matched.choose(experiences, confirmations, 'franka_hand', GRID, BASELINE, 'N')


def test_unknown_trials_count_in_the_denominator() -> None:
    # 22 N: 2 of 2 confirmed; 24 N: 3 confirmed of 5 (2 unconfirmed).
    choice = _choose([(22.0, [SUCCESS, SUCCESS]), (24.0, [SUCCESS] * 3 + [None, None])])
    shares = {c.effort: (c.confirmed_successes, c.trials) for c in choice.candidates}
    assert shares[22.0] == (2, 2) and shares[24.0] == (3, 5)
    assert choice.effort == 22.0


def test_failures_and_unconfirmed_lower_the_share() -> None:
    choice = _choose([(18.0, [SUCCESS, FAILURE]), (16.0, [SUCCESS, None, None])])
    assert choice.effort == 18.0


def test_ties_go_to_the_value_closest_to_the_baseline() -> None:
    choice = _choose([(16.0, [SUCCESS]), (22.0, [SUCCESS]), (24.0, [SUCCESS])])
    assert choice.effort == 22.0


def test_equal_distance_ties_go_to_the_lower_value() -> None:
    choice = _choose([(18.0, [SUCCESS]), (22.0, [SUCCESS])])
    assert choice.effort == 18.0


def test_an_empty_history_selects_the_baseline() -> None:
    choice = matched.choose([], [], 'franka_hand', GRID, BASELINE, 'N')
    assert choice.effort == BASELINE
    assert all(c.trials == 0 for c in choice.candidates)


def test_other_grippers_and_off_grid_efforts_are_not_candidates() -> None:
    experiences, confirmations = _history([(17.0, [SUCCESS]), (22.0, [None])])
    other, other_confirmations = _history([(3.0, [SUCCESS])], 'robotiq_2f85')
    choice = matched.choose(
        experiences + other,
        confirmations + other_confirmations,
        'franka_hand',
        GRID,
        BASELINE,
        'N',
    )
    assert choice.off_grid_trials == 1
    assert sum(c.trials for c in choice.candidates) == 1
    assert choice.effort == BASELINE


def test_the_choice_uses_no_context_and_is_recorded() -> None:
    choice = _choose([(22.0, [SUCCESS])])
    record = choice.to_record()
    assert record['comparator'] == matched.COMPARATOR
    assert record['context'] == 'none: one value per gripper'
    candidates = record['candidates']
    assert isinstance(candidates, list)
    assert record['effort'] == 22.0 and len(candidates) == len(GRID)


def test_the_choice_reads_a_store_as_the_history(tmp_path: Path) -> None:
    experiences, confirmations = _history([(22.0, [SUCCESS, SUCCESS]), (18.0, [SUCCESS, None])])
    entries = [
        (e, tuple(c for c in confirmations if c.trial_ref == e.trial_ref)) for e in experiences
    ]
    store = _store(tmp_path / 'h.db', entries)
    try:
        choice = matched.choose_from_history(store, 'franka_hand', GRID, BASELINE, 'N')
    finally:
        store.close()
    assert choice.effort == 22.0


def test_no_grid_is_refused() -> None:
    with pytest.raises(ValueError, match='no candidate'):
        matched.choose([], [], 'franka_hand', (), BASELINE, 'N')


# Simulation-supervised evidence (05F C15) -------------------------------------


def _labelled(plan: Sequence[tuple[float, Sequence[str]]]) -> matched.MatchedChoice:
    """Choose from unconfirmed trials with supervisory labels (criterion v2 classes)."""
    experiences, labels = [], []
    number = 0
    for effort, classes in plan:
        for classification in classes:
            number += 1
            experience = trial(number, effort=effort)
            experiences.append(experience)
            labels.append(supervisory(experience, classification))
    return matched.choose(experiences, [], 'franka_hand', GRID, BASELINE, 'N', labels=labels)


def test_supervised_successes_count_with_unchanged_rule() -> None:
    choice = _labelled(
        [
            (24.0, ['retained', 'retained', 'lost_during_load']),
            (18.0, ['retained', 'retained']),
        ]
    )
    shares = {c.effort: (c.supervised_successes, c.trials) for c in choice.candidates}
    assert shares[24.0] == (2, 3) and shares[18.0] == (2, 2)
    assert choice.effort == 18.0
    record = choice.to_record()
    assert record['evidence'] == matched.SUPERVISED_EVIDENCE


def test_invalid_evaluations_are_trials_but_never_successes() -> None:
    choice = _labelled([(22.0, ['retained', 'invalid_evaluation']), (18.0, ['retained'])])
    shares = {c.effort: (c.supervised_successes, c.trials) for c in choice.candidates}
    assert shares[22.0] == (1, 2) and choice.effort == 18.0


def test_without_labels_the_confirmed_rule_is_unchanged() -> None:
    experiences = [trial(n, effort=22.0) for n in (1, 2)]
    choice = matched.choose(experiences, [], 'franka_hand', GRID, BASELINE, 'N')
    assert choice.effort == BASELINE and 'evidence' not in choice.to_record()
    candidates = choice.to_record()['candidates']
    assert isinstance(candidates, list)
    assert all('supervised_successes' not in c for c in candidates)


def test_a_confirmed_outcome_outweighs_a_label() -> None:
    failed = trial(1, effort=22.0)
    choice = matched.choose(
        [failed],
        list(confirmed(failed, FAILURE)),
        'franka_hand',
        GRID,
        BASELINE,
        'N',
        labels=[supervisory(failed, 'retained')],
    )
    assert choice.effort == BASELINE
    assert all(c.supervised_successes == 0 for c in choice.candidates)


# Qualified evidence only (06B C07) ---------------------------------------------


def test_incomplete_sweeps_do_not_move_the_matched_choice(tmp_path: Path) -> None:
    """A sweep with stored evidence missing counts neither as success nor as trial."""
    from test_evidence_quality import _index, _sweep

    statuses = {
        'complete_24': ['failure', 'failure', 'failure', 'failure', 'success'],
        'complete_18': ['failure', 'success', 'failure', 'failure', 'failure'],
        'incomplete_24': ['not_stored'] * 4 + ['success'],
    }
    sweeps = [_sweep(100 * (n + 1), s, GRID) for n, s in enumerate(statuses.values())]
    classes = {'success': 'retained', 'failure': 'lost_during_load'}
    experiences = [e for sweep in sweeps for e, _ in sweep if e is not None]
    labels = [
        supervisory(e, classes[status]) for sweep in sweeps for e, status in sweep if e is not None
    ]
    path = tmp_path / 'quality.json'
    quality = load_evidence_quality(path, _index(path, sweeps))

    def choose(index: EvidenceQualityIndex | None) -> matched.MatchedChoice:
        return matched.choose(
            experiences, [], 'franka_hand', GRID, BASELINE, 'N', labels=labels, quality=index
        )

    unqualified = choose(None)
    assert unqualified.effort == 24.0  # 2/3 at 24 N outweighs 1/2 at 18 N
    qualified = choose(quality)
    shares = {c.effort: (c.supervised_successes, c.trials) for c in qualified.candidates}
    assert shares[24.0] == (1, 2) and shares[18.0] == (1, 2)
    assert qualified.effort == 18.0 and qualified.unqualified_trials == 1
    record = qualified.to_record()
    assert record['evidence'] == matched.QUALIFIED_EVIDENCE and record['unqualified_trials'] == 1
    assert 'unqualified_trials' not in unqualified.to_record()


def test_the_quality_rule_needs_supervisory_labels(tmp_path: Path) -> None:
    from test_evidence_quality import _index

    path = tmp_path / 'quality.json'
    quality = load_evidence_quality(path, _index(path, []))
    with pytest.raises(ValueError, match='supervised evidence'):
        matched.choose([], [], 'franka_hand', GRID, BASELINE, 'N', quality=quality)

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
from grasping_control.memory.experience import Experience
from memory_fixtures import confirmed, FAILURE, SUCCESS, trial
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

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
Eligibility gates (05A C14).

Past trials are fixture variants of real trial records; all
confirmations are SYNTHETIC (memory_fixtures).
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import replace
from typing import Any

from confirmation_fixtures import synthetic_confirmation
from grasping_control.memory.confirmation import Confirmation, GraspCausality
from grasping_control.memory.context import ContextValue
from grasping_control.memory.eligibility import (
    assess_eligibility,
    Eligibility,
    NEGATIVE,
    REJECTED,
    SUPPORTING,
)
from grasping_control.memory.evidence import MeasurementValidity, Reliability
from grasping_control.memory.experience import Experience
from memory_fixtures import (
    baseline,
    confirmed,
    D,
    FAILURE,
    retrieved,
    SELECTION,
    SUCCESS,
    trial,
)
import pytest

BASE = baseline()


def _assess(entries: list[tuple[Experience, Sequence[Confirmation]]]) -> Eligibility:
    return assess_eligibility(retrieved(entries), BASE, SELECTION)


def _roles(result: Eligibility) -> list[str]:
    return [e.role for e in result.entries]


def test_the_gates_are_the_approved_values() -> None:
    assert SELECTION.eligibility == {
        'min_similarity': 0.75,
        'min_coverage': 0.70,
        'min_confirmed_successes': 3,
        'initial_effort_band': 0.20,
    }


def test_three_confirmed_identical_successes_activate_memory() -> None:
    result = _assess([(trial(n), confirmed(trial(n), SUCCESS)) for n in (1, 2, 3)])
    assert _roles(result) == [SUPPORTING] * 3 and result.active
    assert result.to_dict()['note'] == 'eligibility gates are not safety guarantees'


def test_two_confirmed_successes_are_insufficient() -> None:
    result = _assess([(trial(n), confirmed(trial(n), SUCCESS)) for n in (1, 2)])
    assert len(result.supporting) == 2 and not result.active
    assert '3 needed' in result.reasons[0]


def test_unknown_outcomes_never_support() -> None:
    result = _assess([(trial(n), ()) for n in range(1, 6)])
    assert _roles(result) == [REJECTED] * 5 and not result.active
    assert all('no confirmed outcome' in e.reasons[0] for e in result.entries)


@pytest.mark.parametrize(
    ('changes', 'reason'),
    [
        ({'reliability': Reliability.INDIRECT}, 'indirect evidence only'),
        ({'grasp_causality': GraspCausality.AMBIGUOUS}, 'no confirmed outcome'),
    ],
)
def test_weak_evidence_never_supports(changes: dict[str, Any], reason: str) -> None:
    past = trial(1)
    result = _assess([(past, (synthetic_confirmation(past, **changes),))])
    (entry,) = result.entries
    assert entry.role == REJECTED and reason in entry.reasons[0]


def test_conflicting_confirmations_never_support() -> None:
    past = trial(1)
    (entry,) = _assess([(past, confirmed(past, SUCCESS, FAILURE))]).entries
    assert entry.role == REJECTED and entry.reasons == ('unresolved conflicting evidence',)


def test_low_similarity_and_low_coverage_are_rejected() -> None:
    dissimilar = trial(
        1, objects={'mass_kg': ContextValue(D, 0.85, 'kg'), 'shape': ContextValue(D, 'box')}
    )
    # 0.20 mass and 0.15 shape lost: similarity 0.65, coverage 1.0
    sparse = trial(2, objects={'grip_width_m': None, 'friction': None})  # coverage 0.55
    result = _assess(
        [(dissimilar, confirmed(dissimilar, SUCCESS)), (sparse, confirmed(sparse, SUCCESS))]
    )
    reasons = {e.ranked.experience_id: e.reasons for e in result.entries}
    assert any('similarity' in r for r in reasons[dissimilar.experience_id])
    assert any('coverage' in r for r in reasons[sparse.experience_id])
    assert not result.active


def test_invalid_observations_are_rejected() -> None:
    invalid = replace(
        trial(1), measurement_validity=MeasurementValidity(10, 0, 10, 'invalid', True)
    )
    (entry,) = _assess([(invalid, confirmed(invalid, SUCCESS))]).entries
    assert entry.role == REJECTED and 'invalid observations' in entry.reasons


@pytest.mark.parametrize(
    ('effort', 'supported'),
    [(16.0, True), (24.0, True), (15.9, False), (24.1, False)],  # baseline 20 N, band 20 %
)
def test_the_initial_effort_must_be_within_the_band(effort: float, supported: bool) -> None:
    assert BASE.parameters.initial_effort == 20.0
    past = trial(1, effort=effort)
    (entry,) = _assess([(past, confirmed(past, SUCCESS))]).entries
    assert (entry.role == SUPPORTING) is supported
    if not supported:
        assert any('outside ±20%' in r for r in entry.reasons)


def test_an_unknown_initial_effort_is_rejected() -> None:
    past = trial(1, effort=None)
    (entry,) = _assess([(past, confirmed(past, SUCCESS))]).entries
    assert entry.reasons == ('initial effort unknown',)


def test_duplicate_records_of_one_trial_count_once() -> None:
    first = trial(1)
    copy = replace(trial(2), provenance=first.provenance)  # the same source record again
    result = _assess(
        [
            (first, confirmed(first, SUCCESS)),
            (copy, confirmed(copy, SUCCESS)),
            (trial(3), confirmed(trial(3), SUCCESS)),
        ]
    )
    assert len(result.supporting) == 2 and not result.active
    assert any('duplicate' in r for e in result.entries for r in e.reasons)


def test_repeated_confirmations_of_one_trial_count_once() -> None:
    past = trial(1)
    many = confirmed(past, SUCCESS, SUCCESS, SUCCESS)  # three operators, one trial
    result = _assess([(past, many), (trial(2), confirmed(trial(2), SUCCESS))])
    assert len(result.supporting) == 2 and not result.active


def test_comparable_confirmed_failures_are_kept_as_negative_evidence() -> None:
    failed = trial(1)
    result = _assess([(failed, confirmed(failed, FAILURE))])
    (entry,) = result.entries
    assert entry.role == NEGATIVE and 'cause not assumed' in entry.reasons[0]


def test_another_gripper_never_reaches_the_gates() -> None:
    robotiq = trial(1, gripper='robotiq_2f85')
    result = retrieved([(robotiq, confirmed(robotiq, SUCCESS))])
    assert result.retrieved == () and len(result.rejected) == 1
    assert assess_eligibility(result, BASE, SELECTION).entries == ()


def test_the_verdict_is_recorded() -> None:
    record: Any = _assess([(trial(1), confirmed(trial(1), SUCCESS))]).to_dict()
    assert record['version'] == 'memory-eligibility/1' and record['active'] is False
    assert record['baseline']['parameters']['initial_effort'] == 20.0
    assert record['entries'][0]['role'] == 'supporting'

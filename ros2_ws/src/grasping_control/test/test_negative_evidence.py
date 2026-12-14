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
Negative evidence against a selected tuple (05A C16).

Past trials are fixture variants of real trial records; all
confirmations are SYNTHETIC (memory_fixtures). No test assumes that a
parameter caused a failure.
"""

from __future__ import annotations

from collections.abc import Sequence

from confirmation_fixtures import synthetic_confirmation
from grasping_control.memory.confirmation import Confirmation
from grasping_control.memory.context import ContextValue
from grasping_control.memory.eligibility import assess_eligibility
from grasping_control.memory.evidence import Reliability
from grasping_control.memory.experience import Experience
from grasping_control.memory.medoid import select_medoid
from grasping_control.memory.negative import (
    ADVISORY,
    CAUTIONARY,
    CONFLICT,
    NegativeReview,
    review_negative_evidence,
)
from grasping_control.memory.selection_config import parse_selection_config, SelectionConfigError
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
from test_memory_medoid import _raw

SUCCESSES = [(t, confirmed(t, SUCCESS)) for t in (trial(1), trial(2), trial(3))]


def _review(
    extra: Sequence[tuple[Experience, Sequence[Confirmation]]],
    successes: Sequence[tuple[Experience, Sequence[Confirmation]]] = SUCCESSES,
) -> NegativeReview:
    eligibility = assess_eligibility(retrieved([*successes, *extra]), baseline(), SELECTION)
    return review_negative_evidence(select_medoid(eligibility, SELECTION), SELECTION)


def _failed(
    number: int, **parameters: float | None
) -> tuple[Experience, tuple[Confirmation, ...]]:
    past = trial(number, 'franka_hand', None, **parameters)
    return past, confirmed(past, FAILURE)


def test_the_conflict_radius_is_unchanged_and_provisionally_frozen() -> None:
    assert SELECTION.conflict_radius == 0.20 and SELECTION.status == 'provisionally_frozen'


def test_no_negative_evidence_keeps_the_selection() -> None:
    review = _review([])
    assert review.findings == () and review.parameters == review.selection.parameters
    assert review.parameters is not None


def test_a_failure_with_the_same_tuple_is_a_conflict() -> None:
    review = _review([_failed(4)])
    (finding,) = review.findings
    assert finding.verdict == CONFLICT and finding.distance == 0.0
    assert review.parameters is None
    assert review.selection.parameters is not None  # the selection itself is unchanged
    assert 'fall back' in review.reasons[0]


def test_a_failure_within_the_radius_is_a_conflict() -> None:
    # |23 - 20| / 4 = 0.75 share on one of five parameters: distance 0.15.
    review = _review([_failed(4, effort=23.0)])
    (finding,) = review.findings
    assert finding.distance == pytest.approx(0.15) and finding.verdict == CONFLICT


def test_a_distant_failure_is_cautionary_only() -> None:
    # Effort 24 and contact speed 0.06: (1.0 + 1.0) / 5 = 0.4 > 0.2.
    review = _review([_failed(4, effort=24.0, contact_speed=0.06)])
    (finding,) = review.findings
    assert finding.verdict == CAUTIONARY and finding.distance == pytest.approx(0.4)
    assert review.parameters == review.selection.parameters


def test_a_distant_failure_does_not_steer_the_choice() -> None:
    # No causation: the selected tuple is the same with or without the failure.
    successes = [
        (t, confirmed(t, SUCCESS))
        for t in (trial(1, effort=18.0), trial(2, effort=20.0), trial(3, effort=22.0))
    ]
    with_failure = _review([_failed(4, effort=17.0, contact_speed=0.06)], successes)
    without = _review([], successes)
    assert with_failure.selection.chosen is not None and without.selection.chosen is not None
    assert with_failure.selection.chosen.experience_id == without.selection.chosen.experience_id


def test_a_nearby_failure_falls_back_rather_than_picking_another_tuple() -> None:
    successes = [
        (t, confirmed(t, SUCCESS))
        for t in (trial(1, effort=17.0), trial(2, effort=20.0), trial(3, effort=23.0))
    ]
    review = _review([_failed(4, effort=20.0)], successes)
    assert review.conflicts and review.parameters is None


def test_unresolved_conflicting_evidence_nearby_is_a_conflict() -> None:
    past = trial(4)
    review = _review([(past, confirmed(past, SUCCESS, FAILURE))])
    (finding,) = review.findings
    assert finding.evidence.value == 'unresolved_conflict' and finding.verdict == CONFLICT
    assert review.parameters is None


def test_indirect_negative_evidence_is_advisory() -> None:
    past = trial(4)
    indirect = (synthetic_confirmation(past, FAILURE, reliability=Reliability.INDIRECT),)
    review = _review([(past, indirect)])
    (finding,) = review.findings
    assert finding.evidence.value == 'indirect_negative' and finding.verdict == ADVISORY
    assert finding.distance == 0.0 and review.parameters == review.selection.parameters


def test_an_incomparable_failure_cannot_be_ruled_out() -> None:
    review = _review([_failed(4, hold_effort=None)])
    (finding,) = review.findings
    assert finding.verdict == CONFLICT and finding.distance is None
    assert 'cannot be compared' in finding.reason


def test_failures_that_are_not_comparable_are_ignored() -> None:
    # Mass and shape differ: similarity 0.65, below the 0.75 gate.
    dissimilar = trial(
        4, objects={'mass_kg': ContextValue(D, 0.9, 'kg'), 'shape': ContextValue(D, 'box')}
    )
    review = _review([(dissimilar, confirmed(dissimilar, FAILURE))])
    assert review.findings == () and review.parameters is not None


def test_nothing_is_reviewed_without_a_selection() -> None:
    review = _review([_failed(4)], SUCCESSES[:2])
    assert review.findings == () and review.parameters is None
    assert review.reasons == ('no tuple selected',)


def test_the_review_is_recorded() -> None:
    recorded = _review([_failed(4)]).to_dict()
    assert recorded['version'] == 'memory-negative-evidence/1'
    assert recorded['blocked'] is True
    assert recorded['note'] == 'no causation is assumed from negative evidence'


@pytest.mark.parametrize('radius', [-0.1, 'near', None])
def test_a_malformed_conflict_radius_is_refused(radius: object) -> None:
    data = _raw()
    data['negative_evidence']['conflict_radius'] = radius
    with pytest.raises(SelectionConfigError):
        parse_selection_config(data)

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
Outcome evidence classification (05A C07).

The experiences are real application trial records (outcome UNKNOWN, as
the current simulation has no retention sensor). Confirmations and the
direct-retention variants are SYNTHETIC fixtures, labelled as such; they
exercise the classification only.
"""

from __future__ import annotations

from dataclasses import replace

from confirmation_fixtures import synthetic_confirmation
from experience_fixtures import adaptive_experience, conventional_record, SIMULATION
from grasping_control.memory.confirmation import (
    ConfirmationKind,
    ConfirmedOutcome,
    GraspCausality,
)
from grasping_control.memory.conversion import convert
from grasping_control.memory.evidence import (
    EvidenceItem,
    OutcomeEvidence,
    OutcomeLabel,
    Reliability,
)
from grasping_control.memory.experience import Experience
from grasping_control.memory.outcome import (
    APPLICATION_DIRECT,
    EvidenceClass,
    OutcomeResolutionError,
    resolve,
    standing,
)
import pytest

EXPERIENCE = adaptive_experience('franka_hand')
SUCCESS, FAILURE = ConfirmedOutcome.SUCCESS, ConfirmedOutcome.FAILURE
OTHER = 'operator:second_station'


def _direct(experience: Experience, label: OutcomeLabel) -> Experience:
    """Return a SYNTHETIC variant with a direct retention measurement (no sensor exists)."""
    indication = 'retained' if label is OutcomeLabel.SUCCESS else 'not_retained'
    evidence = (
        *experience.outcome.evidence,
        EvidenceItem('object_retention', 'retention_sensor', 'measured', indication),
    )
    outcome = OutcomeEvidence(
        label,
        Reliability.DIRECT,
        'synthetic retention measurement (test fixture)',
        'test/0',
        evidence,
        experience.outcome.indications,
    )
    return replace(experience, outcome=outcome)


def _loss_indicated(experience: Experience) -> Experience:
    return replace(
        experience, outcome=replace(experience.outcome, indications=('potential_loss',))
    )


# -- no confirmation ----------------------------------------------------------------


def test_a_real_trial_without_confirmation_has_no_outcome_evidence() -> None:
    assert EXPERIENCE.execution.status == 'succeeded'  # commands completed ...
    resolution = resolve(EXPERIENCE, [])
    assert resolution.label is OutcomeLabel.UNKNOWN  # ... which is not an outcome
    assert resolution.evidence_class is EvidenceClass.NONE
    assert not resolution.admissible and not resolution.synthetic
    assert 'not outcome evidence' in resolution.reasons[-1]


def test_a_conventional_trial_without_confirmation_has_no_outcome_evidence() -> None:
    conventional = convert(conventional_record(), SIMULATION)
    assert resolve(conventional, []).evidence_class is EvidenceClass.NONE


def test_a_potential_loss_indication_is_indirect_negative_evidence() -> None:
    resolution = resolve(_loss_indicated(EXPERIENCE), [])
    assert resolution.evidence_class is EvidenceClass.INDIRECT_NEGATIVE
    assert resolution.label is OutcomeLabel.UNKNOWN and not resolution.admissible


# -- confirmed ----------------------------------------------------------------------


@pytest.mark.parametrize(
    ('outcome', 'expected', 'label'),
    [
        (SUCCESS, EvidenceClass.CONFIRMED_SUCCESS, OutcomeLabel.SUCCESS),
        (FAILURE, EvidenceClass.CONFIRMED_FAILURE, OutcomeLabel.FAILURE),
    ],
)
def test_a_direct_confirmation_confirms_the_outcome(
    outcome: ConfirmedOutcome, expected: EvidenceClass, label: OutcomeLabel
) -> None:
    confirmation = synthetic_confirmation(EXPERIENCE, outcome)
    resolution = resolve(EXPERIENCE, [confirmation])
    assert (resolution.evidence_class, resolution.label) == (expected, label)
    assert resolution.admissible
    assert resolution.supporting == (confirmation.confirmation_id,)
    assert resolution.synthetic  # it rests on a fixture, and says so


def test_the_application_direct_measurement_confirms_on_its_own() -> None:
    resolution = resolve(_direct(EXPERIENCE, OutcomeLabel.SUCCESS), [])
    assert resolution.evidence_class is EvidenceClass.CONFIRMED_SUCCESS
    assert resolution.supporting == (APPLICATION_DIRECT,)
    assert not resolution.synthetic  # (the fixture flag is on confirmations only)


def test_task_level_and_operator_confirmations_agreeing_both_support() -> None:
    operator = synthetic_confirmation(EXPERIENCE)
    task = synthetic_confirmation(
        EXPERIENCE, kind=ConfirmationKind.TASK_LEVEL, source_id='task:place_monitor'
    )
    resolution = resolve(EXPERIENCE, [operator, task])
    assert resolution.evidence_class is EvidenceClass.CONFIRMED_SUCCESS
    assert set(resolution.supporting) == {operator.confirmation_id, task.confirmation_id}


# -- indirect -----------------------------------------------------------------------


@pytest.mark.parametrize(
    ('outcome', 'expected'),
    [(SUCCESS, EvidenceClass.INDIRECT_POSITIVE), (FAILURE, EvidenceClass.INDIRECT_NEGATIVE)],
)
def test_an_indirect_confirmation_is_advisory_only(
    outcome: ConfirmedOutcome, expected: EvidenceClass
) -> None:
    confirmation = synthetic_confirmation(EXPERIENCE, outcome, reliability=Reliability.INDIRECT)
    resolution = resolve(EXPERIENCE, [confirmation])
    assert resolution.evidence_class is expected
    assert resolution.label is OutcomeLabel.UNKNOWN
    assert not resolution.admissible
    assert resolution.indirect == (confirmation.confirmation_id,)


def test_indirect_negative_evidence_dominates_indirect_positive() -> None:
    positive = synthetic_confirmation(EXPERIENCE, reliability=Reliability.INDIRECT)
    resolution = resolve(_loss_indicated(EXPERIENCE), [positive])
    assert resolution.evidence_class is EvidenceClass.INDIRECT_NEGATIVE


def test_indirect_evidence_does_not_overturn_a_confirmation() -> None:
    confirmed = synthetic_confirmation(EXPERIENCE)
    resolution = resolve(_loss_indicated(EXPERIENCE), [confirmed])
    assert resolution.evidence_class is EvidenceClass.CONFIRMED_SUCCESS
    assert any('advisory' in r for r in resolution.reasons)
    assert resolution.indirect == ('application:potential_loss_indication',)


# -- ambiguous, conflicting and amended ---------------------------------------------


def test_an_ambiguous_task_failure_is_insufficient() -> None:
    task_failure = synthetic_confirmation(
        EXPERIENCE,
        FAILURE,
        kind=ConfirmationKind.TASK_LEVEL,
        source_id='task:place_monitor',
        grasp_causality=GraspCausality.AMBIGUOUS,
    )
    resolution = resolve(EXPERIENCE, [task_failure])
    assert resolution.label is OutcomeLabel.UNKNOWN
    assert resolution.evidence_class is EvidenceClass.NONE
    assert resolution.ambiguous == (task_failure.confirmation_id,)
    assert not resolution.admissible


def test_disagreeing_sources_leave_the_outcome_unresolved() -> None:
    success = synthetic_confirmation(EXPERIENCE)
    failure = synthetic_confirmation(EXPERIENCE, FAILURE, source_id=OTHER)
    for order in ([success, failure], [failure, success]):  # order does not choose a side
        resolution = resolve(EXPERIENCE, order)
        assert resolution.evidence_class is EvidenceClass.UNRESOLVED_CONFLICT
        assert resolution.label is OutcomeLabel.UNKNOWN and not resolution.admissible
        assert resolution.supporting == (success.confirmation_id,)
        assert resolution.contradicting == (failure.confirmation_id,)


def test_a_confirmation_contradicting_the_direct_measurement_is_a_conflict() -> None:
    measured_failure = _direct(EXPERIENCE, OutcomeLabel.FAILURE)
    resolution = resolve(measured_failure, [synthetic_confirmation(measured_failure)])
    assert resolution.evidence_class is EvidenceClass.UNRESOLVED_CONFLICT
    assert resolution.contradicting == (APPLICATION_DIRECT,)


def test_only_standing_confirmations_count_and_superseded_ones_are_reported() -> None:
    first = synthetic_confirmation(EXPERIENCE, delay_s=60.0)
    amendment = synthetic_confirmation(
        EXPERIENCE, FAILURE, delay_s=120.0, amends=first.confirmation_id
    )
    assert standing([first, amendment]) == (amendment,)
    resolution = resolve(EXPERIENCE, [first, amendment])
    assert resolution.evidence_class is EvidenceClass.CONFIRMED_FAILURE
    assert resolution.superseded == (first.confirmation_id,)


def test_confirmations_of_another_trial_are_refused() -> None:
    other = adaptive_experience('robotiq_2f85')
    with pytest.raises(OutcomeResolutionError, match='another trial'):
        resolve(EXPERIENCE, [synthetic_confirmation(other)])


def test_the_resolution_is_recorded_completely() -> None:
    resolution = resolve(EXPERIENCE, [synthetic_confirmation(EXPERIENCE)])
    record = resolution.to_dict()
    assert record['version'] == 'outcome-resolution/1'
    assert record['evidence_class'] == 'confirmed_success' and record['admissible'] is True
    assert record['synthetic'] is True
    assert record['trial_ref'] == EXPERIENCE.trial_ref

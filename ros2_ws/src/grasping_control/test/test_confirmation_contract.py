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

"""The outcome confirmation contract, outcome-confirmation/1 (05A C05)."""

from __future__ import annotations

from dataclasses import replace
import json
from typing import Any

from confirmation_fixtures import HELD, synthetic_confirmation, SYNTHETIC_NOTE
from experience_fixtures import adaptive_experience
from grasping_control.memory.confirmation import (
    Authentication,
    COMMAND_CRITERIA,
    confirmation_from_dict,
    CONFIRMATION_SCHEMA,
    ConfirmationError,
    ConfirmationKind,
    ConfirmedOutcome,
    GraspCausality,
    OutcomeCriterion,
)
from grasping_control.memory.evidence import OutcomeLabel, Reliability
import pytest

EXPERIENCE = adaptive_experience()


def test_a_confirmation_links_to_its_trial_and_round_trips() -> None:
    confirmation = synthetic_confirmation(EXPERIENCE)
    assert confirmation.schema == CONFIRMATION_SCHEMA == 'outcome-confirmation/1'
    assert confirmation.trial_ref == EXPERIENCE.trial_ref
    assert confirmation.experience_id == EXPERIENCE.experience_id
    payload = json.loads(confirmation.canonical_json())
    assert confirmation_from_dict(payload) == confirmation
    assert confirmation_from_dict(payload).confirmation_id == confirmation.confirmation_id
    assert confirmation.confirmation_id.startswith('conf-')


def test_task_level_and_operator_confirmations_are_distinct() -> None:
    operator = synthetic_confirmation(EXPERIENCE)
    task = replace(operator, kind=ConfirmationKind.TASK_LEVEL, source_id='task:place_monitor')
    assert operator.kind is not task.kind
    assert operator.confirmation_id != task.confirmation_id


@pytest.mark.parametrize('outcome', list(ConfirmedOutcome))
def test_an_established_outcome_is_the_grasp_outcome(outcome: ConfirmedOutcome) -> None:
    confirmation = synthetic_confirmation(EXPERIENCE, outcome)
    assert confirmation.grasp_outcome() is OutcomeLabel(outcome.value)


@pytest.mark.parametrize('outcome', list(ConfirmedOutcome))
def test_ambiguous_causality_leaves_the_grasp_outcome_unknown(outcome: ConfirmedOutcome) -> None:
    confirmation = synthetic_confirmation(
        EXPERIENCE, outcome, grasp_causality=GraspCausality.AMBIGUOUS
    )
    assert confirmation.grasp_outcome() is OutcomeLabel.UNKNOWN


@pytest.mark.parametrize('identifier', COMMAND_CRITERIA)
def test_command_execution_is_not_a_confirmation_criterion(identifier: str) -> None:
    with pytest.raises(ConfirmationError, match='command execution'):
        OutcomeCriterion(identifier, 'object_retention', 'the command reported success')


@pytest.mark.parametrize('quantity', ['command_status', 'grasp_command', 'aperture', ''])
def test_a_criterion_establishes_a_physical_quantity(quantity: str) -> None:
    with pytest.raises(ConfirmationError, match='quantity'):
        OutcomeCriterion('held_through_transfer', quantity, 'something')


def test_a_criterion_describes_what_was_checked() -> None:
    with pytest.raises(ConfirmationError, match='describes'):
        OutcomeCriterion('held_through_transfer', 'object_retention', ' ')


@pytest.mark.parametrize(
    'source', ['evaluator', 'evaluator:v2', 'simulator:mujoco', 'ground_truth', 'scenario:x']
)
def test_evaluation_data_is_not_a_confirmation_source(source: str) -> None:
    with pytest.raises(ConfirmationError, match='evaluation data'):
        synthetic_confirmation(EXPERIENCE, source_id=source)


def test_a_confirmation_needs_evidence() -> None:
    with pytest.raises(ConfirmationError, match='without evidence'):
        synthetic_confirmation(EXPERIENCE, reliability=Reliability.NONE)
    indirect = synthetic_confirmation(EXPERIENCE, reliability=Reliability.INDIRECT)
    assert indirect.reliability is Reliability.INDIRECT


def test_observation_and_arrival_times_are_kept_and_ordered() -> None:
    confirmation = synthetic_confirmation(EXPERIENCE, delay_s=3600.0)
    assert confirmation.received_at - confirmation.observed_at == pytest.approx(1800.0)
    with pytest.raises(ConfirmationError, match='before the observation'):
        replace(confirmation, received_at=confirmation.observed_at - 1.0)
    with pytest.raises(ConfirmationError, match='finite'):
        replace(confirmation, observed_at=float('nan'))


def test_synthetic_fixtures_are_labelled() -> None:
    confirmation = synthetic_confirmation(EXPERIENCE)
    assert confirmation.synthetic and SYNTHETIC_NOTE in confirmation.note
    with pytest.raises(ConfirmationError, match='synthetic'):
        replace(confirmation, note='operator saw it hold')
    assert not replace(confirmation, synthetic=False, note='').synthetic


def test_references_must_have_their_forms() -> None:
    confirmation = synthetic_confirmation(EXPERIENCE)
    with pytest.raises(ConfirmationError, match='names its trial'):
        replace(confirmation, trial_ref='v2-franka-cyl_s040-r0')
    with pytest.raises(ConfirmationError, match='amends'):
        replace(confirmation, amends='exp-1')
    amendment = replace(confirmation, amends=confirmation.confirmation_id)
    assert amendment.confirmation_id != confirmation.confirmation_id


@pytest.mark.parametrize(
    ('field', 'value', 'message'),
    [
        ('schema', 'outcome-confirmation/2', 'schema'),
        ('kind', 'evaluator', 'malformed'),
        ('authentication', 'trusted', 'malformed'),
        ('outcome', 'unknown', 'malformed'),
        ('grasp_causality', 'likely', 'malformed'),
        ('synthetic', 'yes', 'synthetic'),
        ('observed_at', '12.0', 'number'),
        ('criterion', 'held', 'mapping'),
    ],
)
def test_malformed_payloads_are_refused(field: str, value: object, message: str) -> None:
    payload: Any = synthetic_confirmation(EXPERIENCE).to_dict()
    payload[field] = value
    with pytest.raises(ConfirmationError, match=message):
        confirmation_from_dict(payload)


@pytest.mark.parametrize('field', ['observed_at', 'received_at', 'criterion', 'synthetic'])
def test_every_field_is_required(field: str) -> None:
    payload: Any = synthetic_confirmation(EXPERIENCE).to_dict()
    del payload[field]
    with pytest.raises(ConfirmationError, match='missing'):
        confirmation_from_dict(payload)
    payload = synthetic_confirmation(EXPERIENCE).to_dict()
    payload['evaluator_label'] = 'success'
    with pytest.raises(ConfirmationError, match='unexpected'):
        confirmation_from_dict(payload)


def test_the_contract_keeps_command_execution_and_outcome_apart() -> None:
    # The experience's command status says nothing about the outcome ...
    assert EXPERIENCE.execution.status == 'succeeded'
    assert EXPERIENCE.outcome.label is OutcomeLabel.UNKNOWN
    # ... and a confirmation is a separate record about the physical outcome.
    confirmation = synthetic_confirmation(EXPERIENCE, ConfirmedOutcome.FAILURE)
    assert confirmation.criterion == HELD and confirmation.criterion.quantity in (
        'object_retention',
        'object_placement',
    )
    assert confirmation.grasp_outcome() is OutcomeLabel.FAILURE
    assert confirmation.authentication is Authentication.CONFIGURED

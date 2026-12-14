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

"""Experience schema, context models and outcome evidence (04C C24-C26)."""

from __future__ import annotations

from dataclasses import replace
import json
from typing import Any

from experience_fixtures import adaptive_experience
from grasping_control.memory.context import (
    ContextError,
    ContextSource,
    ContextValue,
    ENVIRONMENT_ATTRIBUTES,
    OBJECT_ATTRIBUTES,
    object_context,
    unavailable,
)
from grasping_control.memory.evidence import (
    EvidenceError,
    EvidenceItem,
    MeasurementValidity,
    OutcomeEvidence,
    OutcomeLabel,
    Reliability,
)
from grasping_control.memory.experience import (
    experience_from_dict,
    ExperienceError,
    IncompatibleSchemaError,
    SCHEMA_VERSION,
)
import pytest

COMMAND = EvidenceItem('command_execution', 'gateway_result', 'measured')
APERTURE = EvidenceItem('aperture_series', 'joint_states', 'estimated')
RETAINED = EvidenceItem('object_retention', 'retention_sensor', 'measured', 'retained')


# -- C24 schema -----------------------------------------------------------------


def test_an_experience_round_trips_through_its_payload() -> None:
    experience = adaptive_experience()
    payload = json.loads(experience.canonical_json())
    assert payload['schema_version'] == SCHEMA_VERSION
    assert experience_from_dict(payload) == experience
    assert experience.content_sha256() == experience_from_dict(payload).content_sha256()


def test_the_schema_has_every_declared_part() -> None:
    payload: Any = adaptive_experience().to_dict()
    assert set(payload) == {
        'schema_version',
        'experience_id',
        'trial_ref',
        'recorded_at',
        'hardware',
        'object_context',
        'environment_context',
        'initial_parameters',
        'observations',
        'adaptive_actions',
        'final_parameters',
        'parameter_selection',
        'execution',
        'outcome',
        'measurement_validity',
        'provenance',
    }
    assert tuple(payload['object_context']) == OBJECT_ATTRIBUTES
    assert tuple(payload['environment_context']) == ENVIRONMENT_ATTRIBUTES


@pytest.mark.parametrize(
    'field', ['outcome', 'hardware', 'provenance', 'measurement_validity', 'trial_ref']
)
def test_a_missing_field_is_refused_never_defaulted(field: str) -> None:
    payload = adaptive_experience().to_dict()
    del payload[field]
    with pytest.raises(ExperienceError, match='missing'):
        experience_from_dict(payload)


def test_a_missing_nested_field_is_refused() -> None:
    payload = adaptive_experience().to_dict()
    del payload['hardware']['effort_unit']  # type: ignore[attr-defined]
    with pytest.raises(ExperienceError):
        experience_from_dict(payload)


def test_another_schema_version_is_incompatible() -> None:
    payload = adaptive_experience().to_dict()
    for version in ('grasp-experience/1', 'grasp-experience/3'):
        # Version 1 is read only through the explicit upgrade (upgrade_v1).
        payload['schema_version'] = version
        with pytest.raises(IncompatibleSchemaError):
            experience_from_dict(payload)
    with pytest.raises(IncompatibleSchemaError):
        replace(adaptive_experience(), schema_version='grasp-experience/0')


def test_non_finite_values_are_refused() -> None:
    experience = adaptive_experience()
    with pytest.raises(ExperienceError):
        replace(experience, recorded_at=float('nan'))


# -- C25 context ----------------------------------------------------------------


def test_unavailable_values_have_no_value_and_others_need_one() -> None:
    with pytest.raises(ContextError):
        ContextValue(ContextSource.UNAVAILABLE, 0.05)
    with pytest.raises(ContextError):
        ContextValue(ContextSource.MEASURED)
    assert not unavailable('not measured').available
    assert ContextValue(ContextSource.DECLARED, 'small').available


def test_every_object_attribute_is_listed_unknown_ones_unavailable() -> None:
    context = object_context(category=ContextValue(ContextSource.DECLARED, 'small'))
    assert context.available() == ('category',)
    assert all(not context.get(n).available for n in OBJECT_ATTRIBUTES if n != 'category')
    with pytest.raises(ContextError, match='unknown'):
        object_context(true_mass_kg=ContextValue(ContextSource.MEASURED, 0.25))


def test_ground_truth_is_not_a_context_source() -> None:
    with pytest.raises(ContextError, match='unknown context source'):
        ContextValue.from_dict(
            {'source': 'simulator', 'value': 0.04, 'unit': 'm', 'note': 'model geometry'}
        )


def test_an_experience_knows_only_the_declared_category_and_an_estimate() -> None:
    experience = adaptive_experience()
    objects = experience.object_context
    assert objects.get('category') == ContextValue(
        ContextSource.DECLARED, 'medium', note='declared by the task'
    )
    assert objects.get('contact_aperture_m').source is ContextSource.ESTIMATED
    for name in ('width_m', 'mass_kg', 'friction', 'shape'):
        assert not objects.get(name).available
    assert experience.environment_context.get('execution').source is ContextSource.DECLARED


# -- C26 evidence ----------------------------------------------------------------


def test_unknown_stays_unknown_with_indirect_evidence() -> None:
    evidence = OutcomeEvidence(
        OutcomeLabel.UNKNOWN, Reliability.INDIRECT, 'no retention sensor', 'r/1', (COMMAND,)
    )
    assert evidence.label is OutcomeLabel.UNKNOWN


@pytest.mark.parametrize('label', [OutcomeLabel.SUCCESS, OutcomeLabel.FAILURE])
def test_indirect_evidence_never_supports_a_definite_outcome(label: OutcomeLabel) -> None:
    with pytest.raises(EvidenceError, match='direct'):
        OutcomeEvidence(
            label, Reliability.INDIRECT, 'stalled on the object', 'r/1', (COMMAND, APERTURE)
        )


def test_only_a_matching_direct_measurement_supports_success() -> None:
    OutcomeEvidence(OutcomeLabel.SUCCESS, Reliability.DIRECT, 'sensor', 'r/1', (RETAINED,))
    with pytest.raises(EvidenceError):
        OutcomeEvidence(OutcomeLabel.FAILURE, Reliability.DIRECT, 'sensor', 'r/1', (RETAINED,))


def test_reliability_must_match_the_evidence() -> None:
    with pytest.raises(EvidenceError, match='reliability'):
        OutcomeEvidence(OutcomeLabel.UNKNOWN, Reliability.DIRECT, 'x', 'r/1', (COMMAND,))
    stale = EvidenceItem('aperture_series', 'joint_states', 'stale')
    OutcomeEvidence(OutcomeLabel.UNKNOWN, Reliability.NONE, 'x', 'r/1', (stale,))


def test_evaluator_evidence_is_refused() -> None:
    with pytest.raises(EvidenceError, match="not the application's"):
        EvidenceItem('object_retention', 'evaluator', 'measured', 'retained')


def test_measurement_validity_counts_add_up() -> None:
    assert MeasurementValidity(10, 9, 1, 'estimated', False).valid
    assert not MeasurementValidity(10, 9, 1, 'estimated', True).valid
    assert not MeasurementValidity(0, 0, 0, 'missing', False).valid
    with pytest.raises(EvidenceError):
        MeasurementValidity(10, 9, 0, 'estimated', False)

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

"""Structured similarity, ranking and compatibility (04C C34-C36)."""

from __future__ import annotations

from dataclasses import replace
from typing import Any

from experience_fixtures import adaptive_experience
from grasping_control.memory.context import (
    ContextSource,
    ContextValue,
    environment_context,
    object_context,
)
from grasping_control.memory.evidence import (
    EvidenceItem,
    MeasurementValidity,
    OutcomeEvidence,
    OutcomeLabel,
    Reliability,
)
from grasping_control.memory.experience import Experience
from grasping_control.memory.similarity import (
    compatibility,
    Query,
    rank,
    similarity,
    SimilarityWeights,
)
import pytest

FRANKA = adaptive_experience('franka_hand', 'medium')
ROBOTIQ = adaptive_experience('robotiq_2f85', 'medium')


def _label(explained: dict[str, object]) -> str:
    reliability = explained['reliability']
    assert isinstance(reliability, dict)
    return str(reliability['outcome_label'])


def declared(value: str) -> ContextValue:
    return ContextValue(ContextSource.DECLARED, value)


def aperture(value: float) -> ContextValue:
    return ContextValue(ContextSource.ESTIMATED, value, 'm')


def with_objects(base: Experience, number: int, **values: ContextValue) -> Experience:
    return replace(
        base,
        experience_id=f'exp-{number:032x}',
        trial_ref=f'trial-{number:024x}',
        object_context=object_context(**values),
    )


def query(**values: ContextValue) -> Query:
    return Query(
        FRANKA.hardware,
        object_context(**values),
        environment_context(execution=declared('simulation')),
    )


def test_identical_known_attributes_score_by_their_share_of_the_weight() -> None:
    past = with_objects(FRANKA, 1, category=declared('medium'), contact_aperture_m=aperture(0.05))
    result = similarity(
        query(category=declared('medium'), contact_aperture_m=aperture(0.05)), past
    )
    weights = SimilarityWeights()
    compared = weights.weights['category'] + weights.weights['contact_aperture_m']
    compared += weights.weights['execution']
    total = sum(weights.weights.values())
    assert result.score == pytest.approx(compared / total)
    assert result.coverage == pytest.approx(compared / total)
    assert 'mass_kg' in result.missing and 'category' not in result.missing


def test_a_missing_attribute_never_increases_similarity() -> None:
    known = with_objects(FRANKA, 1, category=declared('medium'), contact_aperture_m=aperture(0.05))
    unknown = with_objects(FRANKA, 2, category=declared('medium'))  # aperture unavailable
    present = query(category=declared('medium'), contact_aperture_m=aperture(0.05))
    assert similarity(present, unknown).score < similarity(present, known).score
    # Even a distant known value does not score below a missing one.
    distant = with_objects(
        FRANKA, 3, category=declared('medium'), contact_aperture_m=aperture(0.2)
    )
    assert similarity(present, unknown).score == similarity(present, distant).score
    component = {c.attribute: c for c in similarity(present, unknown).components}
    assert component['contact_aperture_m'].status == 'missing_in_experience'
    assert component['contact_aperture_m'].similarity == 0.0


def test_numeric_components_fall_off_linearly_with_their_scale() -> None:
    past = with_objects(FRANKA, 1, contact_aperture_m=aperture(0.05))
    near = similarity(query(contact_aperture_m=aperture(0.055)), past)
    [component] = [c for c in near.components if c.attribute == 'contact_aperture_m']
    assert component.similarity == pytest.approx(1 - 0.005 / 0.02)
    assert 'scale 0.02' in component.explanation


def test_units_must_agree_for_a_numeric_comparison() -> None:
    past = with_objects(FRANKA, 1, contact_aperture_m=aperture(0.05))
    other = ContextValue(ContextSource.ESTIMATED, 0.05, 'rad')
    [component] = [
        c
        for c in similarity(query(contact_aperture_m=other), past).components
        if c.attribute == 'contact_aperture_m'
    ]
    assert component.similarity == 0.0 and 'units differ' in component.explanation


def test_ranking_is_explained_and_top_k() -> None:
    present = query(category=declared('medium'), contact_aperture_m=aperture(0.05))
    pasts = [
        with_objects(FRANKA, 1, category=declared('small'), contact_aperture_m=aperture(0.03)),
        with_objects(FRANKA, 2, category=declared('medium'), contact_aperture_m=aperture(0.05)),
        with_objects(FRANKA, 3, category=declared('medium'), contact_aperture_m=aperture(0.06)),
    ]
    retrieval = rank(present, pasts, k=2)
    assert [r.experience.experience_id for r in retrieval.ranked] == [
        pasts[1].experience_id,
        pasts[2].experience_id,
    ]
    explained: Any = retrieval.ranked[0].to_dict()
    assert explained['rank'] == 1 and explained['compatibility']['compatible']
    assert {c['attribute'] for c in explained['components']} >= {'category', 'mass_kg'}
    assert 'mass_kg' in explained['missing']
    assert explained['reliability']['outcome_label'] == 'unknown'
    assert explained['reliability']['reliability'] == 'indirect'
    assert any('not used in the score' in reason for reason in explained['reasons'])
    record: Any = retrieval.to_dict()
    assert record['weights']['status'] == 'provisional'
    assert 'no recommendation' in record['note']
    assert not any('recommend' in key for entry in record['ranked'] for key in entry)


def test_another_gripper_is_never_retrieved() -> None:
    retrieval = rank(query(category=declared('medium')), [ROBOTIQ, FRANKA], k=5)
    assert [r.experience for r in retrieval.ranked] == [FRANKA]
    [(rejected, reasons)] = retrieval.rejected
    assert rejected == ROBOTIQ.experience_id
    assert any('no cross-gripper transfer' in r for r in reasons)
    assert any('effort semantics' in r for r in reasons)


def test_incompatible_effort_semantics_are_rejected() -> None:
    other = replace(FRANKA.hardware, effort_quantity='driver_torque_limit', effort_unit='N*m')
    check = compatibility(query(), replace(FRANKA, hardware=other))
    assert not check.compatible and any('effort semantics' in r for r in check.reasons)


def test_unsupported_hardware_is_rejected() -> None:
    other = replace(FRANKA.hardware, sensing_calibration='sensing-calibration-v0')
    past = replace(FRANKA, hardware=other)
    assert not compatibility(query(), past).compatible
    assert compatibility(query(), past, supported_hardware=[other.config_id]).compatible


def test_invalid_evidence_is_rejected() -> None:
    invalid = replace(FRANKA, measurement_validity=MeasurementValidity(5, 0, 5, 'invalid', True))
    check = compatibility(query(), invalid)
    assert not check.compatible and any('observations were invalid' in r for r in check.reasons)


def test_outcome_labels_stay_distinct_and_do_not_change_the_score() -> None:
    sensor = EvidenceItem('object_retention', 'retention_sensor', 'measured', 'retained')
    past = with_objects(FRANKA, 1, category=declared('medium'))
    succeeded = replace(
        with_objects(FRANKA, 2, category=declared('medium')),
        outcome=OutcomeEvidence(
            OutcomeLabel.SUCCESS, Reliability.DIRECT, 'retention sensor', 'r/1', (sensor,)
        ),
    )
    present = query(category=declared('medium'))
    assert similarity(present, past).score == similarity(present, succeeded).score
    labels = {_label(r.to_dict()) for r in rank(present, [past, succeeded], 2).ranked}
    assert labels == {'unknown', 'success'}


def test_weights_are_validated() -> None:
    with pytest.raises(ValueError):
        SimilarityWeights(weights={'true_mass': 1.0})
    with pytest.raises(ValueError):
        SimilarityWeights(scales={'width_m': 0.0})
    with pytest.raises(ValueError):
        rank(query(), [FRANKA], k=0)

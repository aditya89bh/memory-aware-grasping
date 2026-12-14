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
Structured similarity with the approved weights (05A C11).

Past experiences are real trial records whose declared context is
replaced by the test's declarations (the declaration API's values with
their units); no outcome or evaluator data is involved in scoring.
"""

from __future__ import annotations

from collections.abc import Callable
import copy
from dataclasses import replace
from pathlib import Path
from typing import Any

from experience_fixtures import adaptive_experience
from grasping_control.memory.context import (
    ContextSource,
    ContextValue,
    environment_context,
    object_context,
)
from grasping_control.memory.experience import Experience
from grasping_control.memory.scoring import (
    GraspQuery,
    QueryError,
    Score,
    score,
    ScoreComponent,
)
from grasping_control.memory.selection_config import (
    APPROVED_WEIGHTS,
    load_selection_config,
    parse_selection_config,
    SelectionConfigError,
)
import pytest
import yaml

CONFIG_PATH = Path(__file__).resolve().parents[1] / 'config' / 'memory_selection.yaml'
CONFIG = load_selection_config(CONFIG_PATH)
BASE = adaptive_experience('franka_hand')
D = ContextSource.DECLARED

OBJECT: dict[str, ContextValue] = {
    'category': ContextValue(D, 'medium'),
    'shape': ContextValue(D, 'cylinder'),
    'grip_width_m': ContextValue(D, 0.04, 'm'),
    'mass_kg': ContextValue(D, 0.25, 'kg'),
    'material': ContextValue(D, 'abs_plastic'),
    'friction': ContextValue(D, 0.5, '1', 'abs on silicone finger pads'),
}
ENVIRONMENT: dict[str, ContextValue] = {
    'expected_load_n': ContextValue(D, 10.0, 'N'),
    'expected_load_direction': ContextValue(D, 'down'),
}


def _query(**changes: ContextValue | None) -> GraspQuery:
    objects, environment = dict(OBJECT), dict(ENVIRONMENT)
    _apply(objects, environment, changes)
    return GraspQuery(
        BASE.hardware,
        object_context(**objects),
        environment_context(**environment),
        decision_time=BASE.recorded_at + 3600.0,
    )


def _past(**changes: ContextValue | None) -> Experience:
    objects, environment = dict(OBJECT), dict(ENVIRONMENT)
    _apply(objects, environment, changes)
    objects['contact_aperture_m'] = BASE.object_context.get('contact_aperture_m')
    environment['execution'] = BASE.environment_context.get('execution')
    return replace(
        BASE,
        object_context=object_context(**objects),
        environment_context=environment_context(**environment),
    )


def _apply(
    objects: dict[str, ContextValue],
    environment: dict[str, ContextValue],
    changes: dict[str, ContextValue | None],
) -> None:
    for name, value in changes.items():
        target = environment if name.startswith(('expected_load', 'measured')) else objects
        if value is None:
            target.pop(name, None)
        else:
            target[name] = value


def _component(result: Score, name: str) -> ScoreComponent:
    return next(c for c in result.components if c.attribute == name)


# -- the configuration -------------------------------------------------------------


def test_the_configuration_states_the_approved_weights_and_provisional_scales() -> None:
    assert CONFIG.status == 'provisionally_frozen' and CONFIG.version == '1.0.0'
    assert {a.name: a.weight for a in CONFIG.attributes} == APPROVED_WEIGHTS
    assert sum(a.weight for a in CONFIG.attributes) == pytest.approx(1.0)
    scales = {a.name: a.scale for a in CONFIG.attributes if a.scale is not None}
    assert scales == {'grip_width_m': 0.04, 'mass_kg': 0.2, 'friction': 0.6, 'expected_load': 10.0}
    assert CONFIG.k == 5 and len(CONFIG.sha256) == 64
    assert CONFIG.identity()['schema'] == 'memory-selection-config/1'


def _raw() -> dict[str, Any]:
    data: dict[str, Any] = yaml.safe_load(CONFIG_PATH.read_text(encoding='utf-8'))
    return data


@pytest.mark.parametrize(
    ('change', 'message'),
    [
        (lambda d: d['similarity']['weights'].update(mass_kg=0.3), 'approved'),
        (lambda d: d['similarity']['weights'].pop('material'), 'exactly'),
        (lambda d: d['similarity']['weights'].update(contact_aperture_m=0.1), 'unknown'),
        (lambda d: d['similarity']['attributes']['mass_kg'].update(scale=0.0), 'positive'),
        (lambda d: d['similarity']['attributes']['mass_kg'].pop('unit'), 'unit'),
        (lambda d: d['similarity']['attributes']['shape'].update(scale=1.0), 'categorical'),
        (lambda d: d['similarity']['attributes']['shape'].update(kind='embedding'), 'kind'),
        (lambda d: d['retrieval'].update(k=0), 'positive integer'),
        (lambda d: d.update(status='tuned'), 'status'),
        (lambda d: d.update(schema='memory-selection-config/0'), 'schema'),
        (lambda d: d.update(learning_rate=0.1), 'unknown'),
    ],
)
def test_a_malformed_configuration_is_refused(
    change: Callable[[dict[str, Any]], object], message: str
) -> None:
    data = _raw()
    change(data)
    with pytest.raises(SelectionConfigError, match=message):
        parse_selection_config(data)


def test_an_in_trial_attribute_cannot_be_configured() -> None:
    data = _raw()
    data['similarity']['attributes']['grip_width_m']['context'] = 'environment'
    with pytest.raises(SelectionConfigError, match='pre-grasp'):
        parse_selection_config(data)


# -- scoring ------------------------------------------------------------------------


def test_identical_declarations_score_one_with_full_coverage() -> None:
    result = score(_query(), _past(), CONFIG)
    assert result.score == pytest.approx(1.0) and result.coverage == pytest.approx(1.0)
    assert result.missing == ()
    assert sum(c.contribution for c in result.components) == pytest.approx(1.0)


def test_nothing_declared_scores_zero_with_no_coverage() -> None:
    nothing = dict.fromkeys([*OBJECT, *ENVIRONMENT])
    result = score(_query(**nothing), _past(), CONFIG)
    assert (result.score, result.coverage) == (0.0, 0.0)
    assert set(result.missing) == set(APPROVED_WEIGHTS)


@pytest.mark.parametrize('name', list(APPROVED_WEIGHTS))
def test_missing_information_scores_zero_and_keeps_its_weight(name: str) -> None:
    removed = (
        {'expected_load_n': None, 'expected_load_direction': None}
        if name == 'expected_load'
        else {name: None}
    )
    weight = APPROVED_WEIGHTS[name]
    for query, past, status in (
        (_query(**removed), _past(), 'missing_in_query'),
        (_query(), _past(**removed), 'missing_in_experience'),
        (_query(**removed), _past(**removed), 'missing_in_both'),
    ):
        result = score(query, past, CONFIG)
        assert result.score == pytest.approx(1.0 - weight)
        assert result.coverage == pytest.approx(1.0 - weight)
        assert _component(result, name).status == status
        assert _component(result, name).weight == weight  # still in the denominator


def test_missing_information_never_raises_the_score() -> None:
    different = {'mass_kg': ContextValue(D, 0.45, 'kg')}  # one full scale away: 0
    compared = score(_query(), _past(**different), CONFIG).score
    missing = score(_query(), _past(mass_kg=None), CONFIG).score
    assert missing <= compared


@pytest.mark.parametrize(
    ('name', 'value', 'unit', 'expected'),
    [
        ('grip_width_m', 0.06, 'm', 0.5),
        ('grip_width_m', 0.10, 'm', 0.0),  # beyond the scale: 0, never negative
        ('mass_kg', 0.30, 'kg', 0.75),
        ('friction', 0.8, '1', 0.5),
    ],
)
def test_numeric_attributes_fall_off_linearly_over_their_scale(
    name: str, value: float, unit: str, expected: float
) -> None:
    past = _past(**{name: ContextValue(D, value, unit, OBJECT[name].note)})
    component = _component(score(_query(), past, CONFIG), name)
    assert component.similarity == pytest.approx(expected)
    assert component.status == 'compared'


def test_another_unit_is_incomparable_not_converted() -> None:
    past = _past(grip_width_m=ContextValue(D, 40.0, 'mm'))
    component = _component(score(_query(), past, CONFIG), 'grip_width_m')
    assert (component.status, component.similarity) == ('compared', 0.0)
    assert 'units' in component.explanation


@pytest.mark.parametrize('name', ['shape', 'material', 'category'])
def test_categorical_attributes_are_equal_or_not(name: str) -> None:
    result = score(_query(), _past(**{name: ContextValue(D, 'box')}), CONFIG)
    assert _component(result, name).similarity == 0.0
    assert result.score == pytest.approx(1.0 - APPROVED_WEIGHTS[name])


def test_the_expected_load_compares_magnitudes_only_in_one_direction() -> None:
    weaker = score(_query(), _past(expected_load_n=ContextValue(D, 5.0, 'N')), CONFIG)
    assert _component(weaker, 'expected_load').similarity == pytest.approx(0.5)
    lateral = score(_query(), _past(expected_load_direction=ContextValue(D, 'lateral')), CONFIG)
    assert _component(lateral, 'expected_load').similarity == 0.0
    assert 'directions differ' in _component(lateral, 'expected_load').explanation
    none = {
        'expected_load_n': ContextValue(D, 0.0, 'N'),
        'expected_load_direction': ContextValue(D, 'none'),
    }
    assert score(_query(**none), _past(**none), CONFIG).score == pytest.approx(1.0)


def test_estimated_values_are_compared_with_their_source_recorded() -> None:
    estimated = ContextValue(ContextSource.ESTIMATED, 0.26, 'kg', 'scale estimate')
    component = _component(score(_query(mass_kg=estimated), _past(), CONFIG), 'mass_kg')
    assert component.similarity == pytest.approx(0.95)
    assert component.query == {'mass_kg': (0.26, 'kg', 'estimated')}


# -- pre-grasp queries -------------------------------------------------------------


def test_a_query_cannot_hold_the_present_contact_aperture() -> None:
    measured = ContextValue(ContextSource.ESTIMATED, 0.035, 'm', 'finger aperture')
    with pytest.raises(QueryError, match='during the grasp'):
        GraspQuery(
            BASE.hardware,
            object_context(**OBJECT, contact_aperture_m=measured),
            environment_context(**ENVIRONMENT),
            BASE.recorded_at,
        )
    with pytest.raises(QueryError, match='during the grasp'):
        GraspQuery(
            BASE.hardware,
            object_context(**OBJECT),
            environment_context(
                **ENVIRONMENT,
                measured_load_n=ContextValue(ContextSource.MEASURED, 9.0, 'N', 'load cell'),
            ),
            BASE.recorded_at,
        )


def test_a_past_contact_aperture_plays_no_part_in_the_score() -> None:
    assert BASE.object_context.get('contact_aperture_m').available
    without = copy.copy(_past())
    objects = dict(without.object_context.attributes)
    objects['contact_aperture_m'] = ContextValue(ContextSource.UNAVAILABLE)
    stripped = replace(without, object_context=object_context(**objects))
    assert score(_query(), stripped, CONFIG) == score(_query(), _past(), CONFIG)


def test_the_score_is_recorded_completely() -> None:
    record = score(_query(), _past(mass_kg=None), CONFIG).to_dict()
    assert record['version'] == 'structured-similarity/1'
    assert record['missing'] == ['mass_kg']
    components: Any = record['components']
    assert [c['attribute'] for c in components] == list(APPROVED_WEIGHTS)
    assert all({'weight', 'contribution', 'explanation'} <= set(c) for c in components)

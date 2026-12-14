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
Context validation across declarations, experiences and stores (05A C04).

Every attribute is checked as each source would supply it (declared,
measured, estimated, unavailable), in wrong units, malformed, missing,
in historical (grasp-experience/1) data, and for whether it is available
before the grasp. The task declarations and experiences used here are
built from the declaration API and real application trial records; no
simulator or evaluator data is read.
"""

from __future__ import annotations

import copy
from typing import Any

from experience_fixtures import adaptive_record, historical_payloads, SIMULATION
from grasping_control.application.declarations import (
    DeclarationError,
    ENVIRONMENT_FIELDS,
    ENVIRONMENT_SPECS,
    EnvironmentDeclaration,
    NOT_DECLARED,
    OBJECT_FIELDS,
    OBJECT_SPECS,
    ObjectDeclaration,
    Spec,
)
from grasping_control.application.recording import trial_record
from grasping_control.application.selection import TaskContext
from grasping_control.attributes import ContextError, ContextSource, ContextValue
from grasping_control.memory.context import (
    ENVIRONMENT_ATTRIBUTES,
    OBJECT_ATTRIBUTES,
    PRE_GRASP_ENVIRONMENT,
    PRE_GRASP_OBJECT,
)
from grasping_control.memory.conversion import ConversionError, convert
from grasping_control.memory.experience import (
    experience_from_dict,
    ExperienceError,
    upgrade_v1,
)
import pytest
from test_adaptive_controller import _adaptive

SPECS: dict[str, Spec] = {**OBJECT_SPECS, **ENVIRONMENT_SPECS}
SOURCES = (ContextSource.DECLARED, ContextSource.MEASURED, ContextSource.ESTIMATED)
# A valid value of every attribute in its canonical unit.
VALID: dict[str, Any] = {
    'shape': 'cylinder',
    'width_m': 0.04,
    'depth_m': 0.04,
    'height_m': 0.06,
    'grip_width_m': 0.039,
    'mass_kg': 0.25,
    'material': 'abs_plastic',
    'friction': 0.5,
    'orientation': 'upright',
    'support': 'removable',
    'expected_load_n': 5.0,
    'expected_load_direction': 'down',
    'expected_load_duration_s': 1.5,
    'measured_load_n': 4.8,
}
# A plausible unit someone might send instead; it is refused, never converted.
WRONG_UNITS = {'m': 'mm', 'kg': 'g', '1': '', 'N': 'kN', 's': 'ms', '': 'm'}


def _declaration(name: str) -> type[ObjectDeclaration] | type[EnvironmentDeclaration]:
    return ObjectDeclaration if name in OBJECT_SPECS else EnvironmentDeclaration


def _entry(name: str, source: ContextSource, **change: object) -> dict[str, Any]:
    entry = {
        'value': VALID[name],
        'unit': SPECS[name].unit,
        'source': source.value,
        'note': f'{source.value} by the test fixture (synthetic)',
    }
    entry.update(change)
    return entry


def _consistent(name: str, values: dict[str, Any]) -> dict[str, Any]:
    """Return a declaration mapping with the companions an attribute needs."""
    if name in ('expected_load_n', 'expected_load_direction'):
        other = 'expected_load_direction' if name == 'expected_load_n' else 'expected_load_n'
        values[other] = _entry(other, ContextSource.DECLARED)
    return values


def test_every_attribute_has_a_valid_example() -> None:
    assert set(VALID) == set(SPECS)


# -- sources ------------------------------------------------------------------------


@pytest.mark.parametrize('name', list(SPECS))
@pytest.mark.parametrize('source', SOURCES, ids=[s.value for s in SOURCES])
def test_each_source_is_accepted_exactly_where_the_attribute_allows_it(
    name: str, source: ContextSource
) -> None:
    data = _consistent(name, {name: _entry(name, source)})
    if source in SPECS[name].sources:
        value = _declaration(name).from_mapping(data).get(name)
        assert (value.source, value.value, value.unit) == (
            source,
            VALID[name],
            SPECS[name].unit,
        )
        assert value.note  # where it came from is kept
    else:
        with pytest.raises(DeclarationError, match='source'):
            _declaration(name).from_mapping(data)


def test_expected_and_measured_load_cannot_swap_sources() -> None:
    assert ContextSource.MEASURED not in SPECS['expected_load_n'].sources
    assert SPECS['measured_load_n'].sources == (ContextSource.MEASURED,)


@pytest.mark.parametrize('name', list(SPECS))
def test_measured_and_estimated_values_must_name_their_origin(name: str) -> None:
    for source in (ContextSource.MEASURED, ContextSource.ESTIMATED):
        if source not in SPECS[name].sources:
            continue
        data = _consistent(name, {name: _entry(name, source, note='')})
        with pytest.raises(DeclarationError, match='note'):
            _declaration(name).from_mapping(data)


@pytest.mark.parametrize('name', list(SPECS))
def test_an_unavailable_attribute_has_no_value(name: str) -> None:
    data = {name: {'value': VALID[name], 'unit': SPECS[name].unit, 'source': 'unavailable'}}
    with pytest.raises(DeclarationError, match='no value'):
        _declaration(name).from_mapping(data)
    stated = _declaration(name).from_mapping(
        {name: {'value': None, 'unit': SPECS[name].unit, 'source': 'unavailable', 'note': 'n/a'}}
    )
    assert not stated.get(name).available and stated.get(name).note == 'n/a'


@pytest.mark.parametrize('source', ['simulator', 'evaluator', 'ground_truth', 'scenario'])
def test_privileged_sources_do_not_exist(source: str) -> None:
    entry = {**_entry('mass_kg', ContextSource.DECLARED), 'source': source}
    with pytest.raises(DeclarationError, match='unknown source'):
        ObjectDeclaration.from_mapping({'mass_kg': entry})
    with pytest.raises(ContextError):
        ContextValue.from_dict({'source': source, 'value': 0.25, 'unit': 'kg', 'note': ''})


# -- units --------------------------------------------------------------------------


@pytest.mark.parametrize('name', list(SPECS))
def test_another_unit_is_refused_never_converted(name: str) -> None:
    unit = WRONG_UNITS[SPECS[name].unit]
    data = _consistent(name, {name: _entry(name, ContextSource.MEASURED, unit=unit)})
    if ContextSource.MEASURED not in SPECS[name].sources:
        data[name]['source'] = 'declared'
    with pytest.raises(DeclarationError, match='unit'):
        _declaration(name).from_mapping(data)


@pytest.mark.parametrize('name', list(SPECS))
def test_a_unit_is_always_stated(name: str) -> None:
    entry = _entry(name, ContextSource.DECLARED)
    del entry['unit']
    with pytest.raises(DeclarationError, match='unit is required'):
        _declaration(name).from_mapping({name: entry})


# -- malformed values ---------------------------------------------------------------

NUMERIC = [n for n, s in SPECS.items() if s.numeric]
CATEGORICAL = [n for n, s in SPECS.items() if not s.numeric]


@pytest.mark.parametrize('name', NUMERIC)
@pytest.mark.parametrize(
    'value', [float('nan'), float('inf'), -1.0, True, '0.04', None, [0.04]], ids=str
)
def test_malformed_numbers_are_refused(name: str, value: object) -> None:
    source = 'measured' if name == 'measured_load_n' else 'declared'
    data = _consistent(name, {name: _entry(name, ContextSource(source), value=value)})
    with pytest.raises(DeclarationError):
        _declaration(name).from_mapping(data)


@pytest.mark.parametrize('name', NUMERIC)
def test_zero_is_accepted_only_where_it_means_something(name: str) -> None:
    source = 'measured' if name == 'measured_load_n' else 'declared'
    data: dict[str, Any] = {name: _entry(name, ContextSource(source), value=0.0)}
    if name == 'expected_load_n':
        data['expected_load_direction'] = _entry(
            'expected_load_direction', ContextSource.DECLARED, value='none'
        )
    if SPECS[name].allow_zero:
        assert _declaration(name).from_mapping(data).get(name).value == 0.0
    else:
        with pytest.raises(DeclarationError, match='positive'):
            _declaration(name).from_mapping(data)


@pytest.mark.parametrize('name', CATEGORICAL)
@pytest.mark.parametrize('value', ['Cylinder', 'two words', '', 7, None])
def test_malformed_categories_are_refused(name: str, value: object) -> None:
    data = _consistent(name, {name: _entry(name, ContextSource.DECLARED, value=value)})
    with pytest.raises(DeclarationError):
        _declaration(name).from_mapping(data)


@pytest.mark.parametrize('name', [n for n in CATEGORICAL if SPECS[n].vocabulary])
def test_closed_vocabularies_refuse_other_identifiers(name: str) -> None:
    data = _consistent(name, {name: _entry(name, ContextSource.DECLARED, value='other_value')})
    with pytest.raises(DeclarationError, match='not one of'):
        _declaration(name).from_mapping(data)


@pytest.mark.parametrize(
    'data',
    [
        {'contact_aperture_m': {'value': 0.03, 'unit': 'm'}},  # measured during the grasp
        {'true_mass_kg': {'value': 0.25, 'unit': 'kg'}},
        {'mass_kg': 0.25},  # not an attribute entry
        {'mass_kg': {'value': 0.25, 'unit': 'kg', 'confidence': 0.9}},
    ],
)
def test_malformed_declarations_name_their_problem(data: dict[str, Any]) -> None:
    with pytest.raises(DeclarationError):
        ObjectDeclaration.from_mapping(data)


# -- missing information ------------------------------------------------------------


def test_missing_information_stays_unavailable_through_the_experience() -> None:
    task = {'object': {'mass_kg': _entry('mass_kg', ContextSource.DECLARED)}}
    trial = _adaptive('franka_hand').run(object_category='medium', **task)
    experience = convert(trial_record(trial), SIMULATION)
    objects = experience.object_context
    assert 'mass_kg' in objects.available()
    assert set(objects.available()) <= {'category', 'mass_kg', 'contact_aperture_m'}
    for name in OBJECT_FIELDS:
        if name != 'mass_kg':
            value = objects.get(name)
            assert not value.available and value.value is None
            assert value.note == NOT_DECLARED
    for name in ENVIRONMENT_FIELDS:
        assert not experience.environment_context.get(name).available


def test_an_experience_never_lacks_an_attribute() -> None:
    payload: Any = convert(adaptive_record(), SIMULATION).to_dict()
    for context in ('object_context', 'environment_context'):
        for name in list(payload[context]):
            damaged = copy.deepcopy(payload)
            del damaged[context][name]
            with pytest.raises(ExperienceError, match='missing'):
                experience_from_dict(damaged)


def test_a_malformed_stored_attribute_is_refused() -> None:
    payload: Any = convert(adaptive_record(), SIMULATION).to_dict()
    payload['object_context']['mass_kg'] = {
        'source': 'unavailable',
        'value': 0.25,
        'unit': 'kg',
        'note': '',
    }
    with pytest.raises(ExperienceError):
        experience_from_dict(payload)


def test_a_malformed_declaration_in_a_record_refuses_the_conversion() -> None:
    record = copy.deepcopy(adaptive_record())
    record['declarations'] = {
        'object': {'schema': 'object-declaration/1', 'attributes': {'mass_kg': 'heavy'}}
    }
    with pytest.raises(ConversionError, match='object declaration'):
        convert(record, SIMULATION)


# -- historical compatibility -------------------------------------------------------


def test_historical_experiences_keep_their_known_values_and_gain_no_others() -> None:
    for payload in historical_payloads():
        upgraded = experience_from_dict(upgrade_v1(payload))
        known = {n for n, v in payload['object_context'].items() if v['source'] != 'unavailable'}
        assert set(upgraded.object_context.available()) == known
        assert set(upgraded.environment_context.available()) == {
            n for n, v in payload['environment_context'].items() if v['source'] != 'unavailable'
        }


def test_a_version_2_payload_cannot_carry_the_version_1_external_load() -> None:
    payload: Any = convert(adaptive_record(), SIMULATION).to_dict()
    payload['environment_context']['external_load'] = {
        'source': 'unavailable',
        'value': None,
        'unit': '',
        'note': '',
    }
    with pytest.raises(ExperienceError, match='unexpected'):
        experience_from_dict(payload)


# -- pre-grasp availability ---------------------------------------------------------


def test_every_declarable_attribute_is_an_experience_attribute() -> None:
    assert set(OBJECT_FIELDS) | {'category'} == set(PRE_GRASP_OBJECT)
    assert set(ENVIRONMENT_FIELDS) <= set(ENVIRONMENT_ATTRIBUTES)
    assert set(OBJECT_ATTRIBUTES) - set(PRE_GRASP_OBJECT) == {'contact_aperture_m'}


def test_in_grasp_measurements_cannot_be_declared_before_the_grasp() -> None:
    with pytest.raises(DeclarationError, match='unknown'):
        ObjectDeclaration.from_mapping({'contact_aperture_m': {'value': 0.03, 'unit': 'm'}})
    assert 'measured_load_n' not in PRE_GRASP_ENVIRONMENT
    assert 'contact_aperture_m' not in PRE_GRASP_OBJECT


@pytest.mark.parametrize('gripper', ['franka_hand', 'robotiq_2f85'])
def test_the_pre_grasp_context_is_what_the_task_declared_before_the_trial(gripper: str) -> None:
    task = {
        'object_category': 'medium',
        'object': {n: _entry(n, ContextSource.DECLARED) for n in ('shape', 'mass_kg')},
        'environment': {'orientation': _entry('orientation', ContextSource.DECLARED)},
    }
    before: Any = TaskContext.from_mapping({'trial_id': 'trial-1', **task}).declarations()
    trial = _adaptive(gripper).run(**task)
    experience = convert(trial_record(trial), SIMULATION)
    declared_object = ObjectDeclaration.from_record(before['object'])
    declared_environment = EnvironmentDeclaration.from_record(before['environment'])
    for name in OBJECT_FIELDS:
        if declared_object.get(name).available:
            assert experience.object_context.get(name) == declared_object.get(name)
    for name in ENVIRONMENT_FIELDS:
        if declared_environment.get(name).available:
            assert experience.environment_context.get(name) == declared_environment.get(name)
    # The only object attribute the trial itself added is measured during it.
    added = set(experience.object_context.available()) - set(declared_object.available())
    assert added <= {'category', 'contact_aperture_m'}

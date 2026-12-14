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
"""Declared object and environment context: task inputs, records, experiences (05A C01-C02)."""

from typing import Any

from grasping_control.application.declarations import (
    DeclarationError,
    ENVIRONMENT_FIELDS,
    EnvironmentDeclaration,
    OBJECT_FIELDS,
    ObjectDeclaration,
)
from grasping_control.application.policy import PolicyTrial
from grasping_control.application.recording import RECORD_SCHEMA, trial_record
from grasping_control.application.records import GraspCommand
from grasping_control.application.selection import TaskContext
from grasping_control.attributes import ContextSource, ContextValue
from grasping_control.memory.conversion import convert
import pytest
from test_adaptive_controller import _adaptive, operations
from test_grasp_policy import _conventional

SIMULATION = ContextValue(ContextSource.DECLARED, 'simulation')
OBJECT = {
    'shape': {'value': 'cylinder', 'unit': ''},
    'width_m': {'value': 0.05, 'unit': 'm'},
    'height_m': {'value': 0.06, 'unit': 'm'},
    'grip_width_m': {'value': 0.05, 'unit': 'm'},
    'mass_kg': {'value': 0.25, 'unit': 'kg', 'source': 'measured', 'note': 'scale at intake'},
    'material': {'value': 'pla', 'unit': ''},
    'friction': {'value': 0.5, 'unit': '1', 'source': 'estimated', 'note': 'pad/pla, catalogue'},
}


def _commands(trial: PolicyTrial) -> list[tuple[object, ...]]:
    requests: list[GraspCommand] = [r.request for r in trial.record.results]
    return [
        (c.command_id, c.operation, c.aperture_m, c.speed, c.effort, c.timeout_s, c.profile_id)
        for c in requests
    ]


def test_declared_attributes_keep_unit_source_and_note() -> None:
    declared = ObjectDeclaration.from_mapping(OBJECT)
    assert declared.available() == (
        'shape',
        'width_m',
        'height_m',
        'grip_width_m',
        'mass_kg',
        'material',
        'friction',
    )
    mass = declared.get('mass_kg')
    assert (mass.source, mass.value, mass.unit, mass.note) == (
        ContextSource.MEASURED,
        0.25,
        'kg',
        'scale at intake',
    )
    assert declared.get('shape').source is ContextSource.DECLARED
    depth = declared.get('depth_m')
    assert not depth.available and depth.value is None and depth.note == 'not declared by the task'


def test_nothing_declared_means_every_attribute_unavailable() -> None:
    context = TaskContext('trial-1', 'medium')
    assert context.declared_object.available() == ()
    record = context.declarations()['object']
    assert isinstance(record, dict) and set(record['attributes']) == set(OBJECT_FIELDS)
    assert all(v['source'] == 'unavailable' for v in record['attributes'].values())


@pytest.mark.parametrize(
    'entry',
    [
        {'colour': {'value': 'red', 'unit': ''}},  # unknown attribute
        {'mass_kg': {'value': 250, 'unit': 'g'}},  # another unit: never converted
        {'mass_kg': {'value': 0.25}},  # no unit
        {'mass_kg': {'value': -0.25, 'unit': 'kg'}},
        {'mass_kg': {'value': True, 'unit': 'kg'}},
        {'width_m': {'value': float('nan'), 'unit': 'm'}},
        {'shape': {'value': 'banana', 'unit': ''}},
        {'friction': {'value': 0.5, 'unit': '1'}},  # no surface pair
        {'mass_kg': {'value': 0.25, 'unit': 'kg', 'source': 'estimated'}},  # no origin
        {'mass_kg': {'value': 0.25, 'unit': 'kg', 'source': 'evaluator'}},
        {'mass_kg': {'value': 0.25, 'unit': 'kg', 'source': 'unavailable'}},
        {'mass_kg': {'value': 0.25, 'unit': 'kg', 'stamp': 3.0}},  # unknown field
    ],
)
def test_malformed_declarations_are_refused(entry: dict[str, object]) -> None:
    with pytest.raises(DeclarationError):
        ObjectDeclaration.from_mapping(entry)
    with pytest.raises(ValueError):
        TaskContext.from_mapping({'trial_id': 't', 'object': entry})


def test_declarations_are_recorded_and_kept_by_experiences() -> None:
    the = _adaptive('franka_hand')
    trial = the.run(object_category='medium', object=OBJECT)
    record = trial_record(trial)
    assert record['schema'] == RECORD_SCHEMA == 'conventional-grasp-record/3'
    declarations = record['declarations']
    assert isinstance(declarations, dict)
    assert ObjectDeclaration.from_record(declarations['object']) == (
        ObjectDeclaration.from_mapping(OBJECT)
    )
    experience = convert(record)
    objects = experience.object_context
    assert objects.get('mass_kg').source is ContextSource.MEASURED
    assert objects.get('friction').note == 'pad/pla, catalogue'
    assert objects.get('shape').value == 'cylinder' and objects.get('width_m').value == 0.05


def test_a_version_2_record_keeps_the_object_unavailable() -> None:
    trial = _adaptive('franka_hand').run(object_category='medium', object=OBJECT)
    record = trial_record(trial)
    record['schema'] = 'conventional-grasp-record/2'
    del record['declarations']
    objects = convert(record).object_context
    assert all(not objects.get(n).available for n in ('width_m', 'mass_kg', 'friction', 'shape'))


@pytest.mark.parametrize('name', ['franka_hand', 'robotiq_2f85'])
def test_declarations_do_not_change_adaptive_decisions(name: str) -> None:
    plain = _adaptive(name).run(object_category='medium')
    declared = _adaptive(name).run(object_category='medium', object=OBJECT)
    assert operations(plain) == operations(declared)
    assert _commands(plain) == _commands(declared)
    assert plain.termination is declared.termination
    assert plain.final_effort == declared.final_effort


def test_declarations_do_not_change_the_conventional_profile() -> None:
    plain = _conventional().run(
        TaskContext.from_mapping({'trial_id': 'a', 'object_category': 'medium'})
    )
    declared = _conventional().run(
        TaskContext.from_mapping({'trial_id': 'a', 'object_category': 'medium', 'object': OBJECT})
    )
    assert plain.selection == declared.selection
    assert _commands(plain) == _commands(declared)


ENVIRONMENT: dict[str, dict[str, Any]] = {
    'orientation': {'value': 'upright', 'unit': ''},
    'support': {'value': 'removable', 'unit': ''},
    'expected_load_n': {'value': 5.0, 'unit': 'N'},
    'expected_load_direction': {'value': 'down', 'unit': ''},
    'expected_load_duration_s': {'value': 1.5, 'unit': 's'},
}


def test_expected_conditions_are_declared_and_the_measured_load_unavailable() -> None:
    environment = EnvironmentDeclaration.from_mapping(ENVIRONMENT)
    assert environment.get('expected_load_n').source is ContextSource.DECLARED
    assert environment.get('expected_load_n').unit == 'N'
    measured = environment.get('measured_load_n')
    assert not measured.available and measured.note == 'not declared by the task'
    context = TaskContext.from_mapping({'trial_id': 't', 'environment': ENVIRONMENT})
    assert context.declared_environment == environment
    record = context.declarations()
    assert set(record) == {'object', 'environment'}
    environment_record = record['environment']
    assert isinstance(environment_record, dict)
    assert set(environment_record['attributes']) == set(ENVIRONMENT_FIELDS)


@pytest.mark.parametrize(
    'entry',
    [
        # An expectation is never a measurement, and a measurement never an expectation.
        {'expected_load_n': {'value': 5.0, 'unit': 'N', 'source': 'measured', 'note': 'cell'}},
        {'measured_load_n': {'value': 5.0, 'unit': 'N'}},
        {'measured_load_n': {'value': 5.0, 'unit': 'N', 'source': 'estimated', 'note': 'm'}},
        {'expected_load_n': {'value': 500.0, 'unit': 'g'}},
        {'expected_load_n': {'value': -1.0, 'unit': 'N'}},
        {'expected_load_direction': {'value': 'sideways', 'unit': ''}},
        {'expected_load_duration_s': {'value': 0.0, 'unit': 's'}},
        {'orientation': {'value': 'tilted', 'unit': ''}},
        {'support': {'value': 'Removable Pedestal', 'unit': ''}},
        # A zero load has direction 'none' and only a zero load has it.
        {
            'expected_load_n': {'value': 0.0, 'unit': 'N'},
            'expected_load_direction': {'value': 'down', 'unit': ''},
        },
        {
            'expected_load_n': {'value': 5.0, 'unit': 'N'},
            'expected_load_direction': {'value': 'none', 'unit': ''},
        },
    ],
)
def test_malformed_environment_declarations_are_refused(entry: dict[str, object]) -> None:
    with pytest.raises(DeclarationError):
        EnvironmentDeclaration.from_mapping(entry)
    with pytest.raises(ValueError):
        TaskContext.from_mapping({'trial_id': 't', 'environment': entry})


def test_no_load_expected_is_a_declared_zero() -> None:
    environment = EnvironmentDeclaration.from_mapping(
        {
            'expected_load_n': {'value': 0.0, 'unit': 'N'},
            'expected_load_direction': {'value': 'none', 'unit': ''},
        }
    )
    assert environment.get('expected_load_n').value == 0.0
    assert environment.available() == ('expected_load_n', 'expected_load_direction')


def test_the_declared_environment_reaches_the_experience() -> None:
    trial = _adaptive('franka_hand').run(object_category='medium', environment=ENVIRONMENT)
    record = trial_record(trial)
    experience = convert(record, {'execution': SIMULATION})
    support = experience.environment_context.get('support')
    assert (support.source, support.value) == (ContextSource.DECLARED, 'removable')
    for name, declared in ENVIRONMENT.items():
        value = experience.environment_context.get(name)
        assert (value.source, value.value, value.unit) == (
            ContextSource.DECLARED,
            declared['value'],
            declared['unit'],
        )
    # Nothing was measured: unavailable, never filled from the declaration.
    assert not experience.environment_context.get('measured_load_n').available
    with pytest.raises(ValueError, match='both the deployment and the task'):
        convert(record, {'support': ContextValue(ContextSource.DECLARED, 'fixture')})


@pytest.mark.parametrize('name', ['franka_hand', 'robotiq_2f85'])
def test_environment_declarations_do_not_change_adaptive_decisions(name: str) -> None:
    plain = _adaptive(name).run(object_category='medium')
    declared = _adaptive(name).run(object_category='medium', environment=ENVIRONMENT)
    assert _commands(plain) == _commands(declared)
    assert plain.termination is declared.termination
    assert plain.final_effort == declared.final_effort

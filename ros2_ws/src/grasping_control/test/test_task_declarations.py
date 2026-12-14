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
"""Declared object context in task inputs, trial records and experiences (05A C01)."""

from grasping_control.application.declarations import (
    DeclarationError,
    OBJECT_FIELDS,
    ObjectDeclaration,
)
from grasping_control.application.policy import PolicyTrial
from grasping_control.application.recording import RECORD_SCHEMA, trial_record
from grasping_control.application.records import GraspCommand
from grasping_control.application.selection import TaskContext
from grasping_control.attributes import ContextSource
from grasping_control.memory.conversion import convert
import pytest
from test_adaptive_controller import _adaptive, operations
from test_grasp_policy import _conventional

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

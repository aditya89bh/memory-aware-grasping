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


"""Task inputs version 2.0.0 for E2 (06A): version 1.0.0 unchanged plus the validation objects."""

from __future__ import annotations

from grasping_simulation.experimental_scenarios import load_scenarios, V2_FILE
from offline_tools import task_inputs
import yaml

V1 = yaml.safe_load(task_inputs.DEFAULT_FILE.read_text(encoding='utf-8'))
V2 = yaml.safe_load(task_inputs.V2_FILE.read_text(encoding='utf-8'))


def _objects(split: str) -> set[str]:
    return {s.object_name for s in load_scenarios(V2_FILE).scenarios(split)}


def test_both_committed_files_are_their_generator_output() -> None:
    assert task_inputs.build(1) == V1
    assert task_inputs.build(2) == V2


def test_version_2_keeps_every_version_1_declaration_unchanged() -> None:
    assert V2['version'] == '2.0.0'
    assert V1['version'] == '1.0.0'
    assert V2['loads'] == V1['loads']
    for name, declaration in V1['objects'].items():
        assert V2['objects'][name] == declaration


def test_version_2_adds_exactly_the_validation_objects_and_nothing_else() -> None:
    added = set(V2['objects']) - set(V1['objects'])
    assert added == _objects('validation')
    assert len(added) == 8
    # exactly development and validation: no reserved-evaluation object is declared
    assert set(V2['objects']) == _objects('development') | _objects('validation')


def test_every_object_has_provenance_and_the_added_ones_name_validation() -> None:
    provenance = V2['provenance']
    assert set(provenance) == set(V2['objects'])
    for name, entry in provenance.items():
        split = 'validation' if name not in V1['objects'] else 'development'
        assert entry['split'] == split
        assert entry['introduced_in'] == ('2.0.0' if split == 'validation' else '1.0.0')
        assert entry['kind'] == 'externally supplied task information, declared before the grasp'
        assert entry['catalogue']


def test_declarations_are_declared_or_estimated_task_information_only() -> None:
    attributes = {'shape', 'width_m', 'depth_m', 'height_m', 'grip_width_m', 'mass_kg', 'friction'}
    for declaration in V2['objects'].values():
        assert set(declaration) <= attributes
        for entry in declaration.values():
            assert entry['source'] in ('declared', 'estimated')


def test_version_2_loads_and_serves_every_validation_trial() -> None:
    inputs = task_inputs.load_task_inputs(task_inputs.V2_FILE)
    assert inputs.version == '2.0.0'
    for scenario in load_scenarios(V2_FILE).scenarios('validation'):
        context = inputs.context(
            scenario.scenario_id, scenario.object_name, scenario.load.name, None
        )
        assert context is not None

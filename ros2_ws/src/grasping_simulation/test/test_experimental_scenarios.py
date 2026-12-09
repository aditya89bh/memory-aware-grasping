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

"""Versioned experimental scenarios: splits, provenance and conditions."""

import hashlib
from pathlib import Path

from grasping_simulation import experimental_scenarios, object_library, scenes
from grasping_simulation.evaluation import RetentionCriteria
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
SCENARIOS = experimental_scenarios.load_scenarios(
    PACKAGE / 'config' / 'experimental_scenarios_v1.yaml'
)
LIBRARY = object_library.load_library(PACKAGE / 'config' / 'object_library.yaml')


def test_the_library_is_the_recorded_one() -> None:
    assert SCENARIOS.library_version == LIBRARY.version
    manifest = PACKAGE / 'mjcf' / 'objects' / LIBRARY.directory / 'manifest.json'
    assert hashlib.sha256(manifest.read_bytes()).hexdigest() == SCENARIOS.library_manifest_sha256


def test_the_generated_objects_are_split_as_recorded() -> None:
    families: dict[str, list[str]] = {}
    for spec in LIBRARY.objects:
        families.setdefault(spec.family, []).append(spec.name)
    assignment = SCENARIOS.assignment
    computed = experimental_scenarios.assign_splits(
        families, assignment['seed'], assignment['pattern']
    )
    for split in experimental_scenarios.SPLITS:
        original = assignment['original'].get(split, [])
        assert sorted(SCENARIOS.splits[split]) == sorted(computed[split] + original), split


def test_every_object_is_in_exactly_one_split() -> None:
    every = [name for names in SCENARIOS.splits.values() for name in names]
    assert len(every) == len(set(every)) == len(LIBRARY.objects) + len(scenes.OBJECTS)
    assert set(every) == set(LIBRARY.names) | set(scenes.OBJECTS)


def test_the_original_objects_keep_their_tuning_roles() -> None:
    assert SCENARIOS.split_of('cylinder_d30') == 'development'
    assert SCENARIOS.split_of('cylinder_d70') == 'development'
    assert SCENARIOS.split_of('cylinder_d50') == 'validation'
    assert SCENARIOS.split_of('cube_40') == 'validation'
    assert not set(scenes.OBJECTS) & set(SCENARIOS.splits['reserved_evaluation'])


def test_each_split_spans_several_shapes() -> None:
    for split in experimental_scenarios.SPLITS:
        shapes = {
            LIBRARY.get(name).shape for name in SCENARIOS.splits[split] if name in LIBRARY.names
        }
        assert len(shapes) >= 3, (split, shapes)


def test_the_reference_load_is_the_retention_criterion() -> None:
    criterion = RetentionCriteria()
    (reference,) = [load for load in SCENARIOS.loads if load.reference]
    assert reference.force_n == (0.0, 0.0, -criterion.load_n)
    assert SCENARIOS.retention == {
        'max_displacement_m': criterion.max_displacement_m,
        'window_s': criterion.window_s,
    }


def test_the_reserved_split_needs_an_explicit_request() -> None:
    with pytest.raises(PermissionError, match='reserved'):
        SCENARIOS.scenarios('reserved_evaluation')
    reserved = SCENARIOS.scenarios('reserved_evaluation', allow_reserved=True)
    assert {s.object_name for s in reserved} == set(SCENARIOS.splits['reserved_evaluation'])


def test_scenarios_are_reproducible_and_unique() -> None:
    first = SCENARIOS.scenarios('development')
    again = experimental_scenarios.load_scenarios(
        PACKAGE / 'config' / 'experimental_scenarios_v1.yaml'
    ).scenarios('development')
    assert first == again
    assert len({s.scenario_id for s in first}) == len(first)
    expected = (
        len(SCENARIOS.grippers)
        * len(SCENARIOS.splits['development'])
        * SCENARIOS.repetitions
        * len(SCENARIOS.loads)
    )
    assert len(first) == expected
    for scenario in first:
        if scenario.repetition == 0:
            assert scenario.offset_m == (0.0, 0.0)
        assert max(abs(value) for value in scenario.offset_m) <= SCENARIOS.max_offset_m


def test_assignment_spreads_small_families() -> None:
    splits = experimental_scenarios.assign_splits(
        {'a': ['a1', 'a2'], 'b': ['b1', 'b2']},
        1,
        ['development', 'validation', 'development', 'reserved_evaluation'],
    )
    assert sum(len(names) for names in splits.values()) == 4
    assert len(splits['development']) == 2
    with pytest.raises(ValueError, match='unknown splits'):
        experimental_scenarios.assign_splits({'a': ['a1']}, 1, ['training'])

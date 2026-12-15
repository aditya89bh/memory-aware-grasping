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
Explicit task inputs of the experience collection (05B C11).

The memory-aware controller retrieves experiences by object and
environment **context**, and that context may only come from what the task
declares (05A C01, C02), never from the simulator, the evaluator or a
scenario name. This module writes and reads the collection's task inputs:
one declaration per object and one per load, in ``task_inputs_v1.yaml``,
which is committed and reviewed like any other input.

Where the declarations come from (the task's knowledge, stated once):

- **object**: the object catalogue, i.e. the object library v1 declaration
  (``grasping_simulation/config/object_library.yaml``) or, for the shared
  objects, their published dimensions. Shape, dimensions, gripping width
  and mass are ``declared``; friction, where the catalogue gives one, is an
  ``estimated`` coefficient for the object surface against the finger pads;
  the shared objects publish none, so it stays unavailable. Material is
  not in the catalogue and stays unavailable;
- **environment**: what the bench will do, which the task knows: upright on
  an anchored removable support, and the expected load (magnitude,
  direction, duration) of the scenario's load. Expected, not measured.

    python benchmarks/experience_collection/task_inputs.py \
        --output benchmarks/experience_collection/task_inputs_v1.yaml

**Version 2.0.0** (06A, for E2): the same declarations, by the same rules
and from the same catalogue, for the development **and validation**
objects. Every version 1.0.0 entry is carried over unchanged; the eight
validation objects are added. Each object's ``provenance`` names where its
declaration comes from (the catalogue it was taken from, the split it
serves, the version that introduced it). These are externally supplied
task information, given to the controller before the grasp, exactly as
for the development objects: nothing is measured, nothing comes from the
simulator at run time, and nothing is read from an evaluation. The
reserved split is never declared.

    python benchmarks/experience_collection/task_inputs.py --version 2 \
        --output benchmarks/experience_collection/task_inputs_v2.yaml
"""

from __future__ import annotations

import argparse
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import sys

from grasping_control.application.selection import TaskContext
from grasping_simulation import scenes
from grasping_simulation.experimental_scenarios import load_scenarios
from grasping_simulation.experimental_scenarios import V2_FILE as V2_SCENARIOS
from grasping_simulation.object_library import load_library
import yaml

SCHEMA = 'collection-task-inputs/1'
HERE = Path(__file__).resolve().parent
DEFAULT_FILE = HERE / 'task_inputs_v1.yaml'
V2_FILE = HERE / 'task_inputs_v2.yaml'
# version -> (version string, splits declared)
VERSIONS: Mapping[int, tuple[str, tuple[str, ...]]] = {
    1: ('1.0.0', ('development',)),
    2: ('2.0.0', ('development', 'validation')),
}
INTRODUCED = {'development': '1.0.0', 'validation': '2.0.0'}
# Category widths a task declares (benchmarks/ros_retention, the 03 profiles).
SHAPES = {
    'cylinder': 'cylinder',
    'box': 'box',
    'box_diagonal': 'box',
    'sphere': 'sphere',
    'capsule': 'irregular',
}
SHARED_SHAPES = {
    'cylinder_d30': 'cylinder',
    'cylinder_d50': 'cylinder',
    'cylinder_d70': 'cylinder',
    'cube_40': 'box',
}
FRICTION_NOTE = 'object surface against the finger pads; catalogue value (object library v1)'
LOAD_DURATION_S = 1.0  # the retention window of scenario set v2


def _value(
    value: object, unit: str, source: str = 'declared', note: str = ''
) -> dict[str, object]:
    entry: dict[str, object] = {'value': value, 'unit': unit, 'source': source}
    if note:
        entry['note'] = note
    return entry


def object_declaration(name: str) -> dict[str, object]:
    """Return the catalogue's declaration of object ``name``."""
    if name in scenes.OBJECTS:
        shared = scenes.OBJECTS[name]
        return {
            'shape': _value(SHARED_SHAPES[name], ''),
            'width_m': _value(shared.width, 'm'),
            'depth_m': _value(shared.width, 'm'),
            'height_m': _value(shared.height, 'm'),
            'grip_width_m': _value(shared.width, 'm'),
            'mass_kg': _value(shared.mass, 'kg'),
        }
    spec = load_library(scenes.library_config()).get(name)
    return {
        'shape': _value(SHAPES[spec.shape], ''),
        'width_m': _value(round(spec.width, 6), 'm'),
        'depth_m': _value(round(spec.width, 6), 'm'),
        'height_m': _value(spec.height, 'm'),
        'grip_width_m': _value(round(spec.width, 6), 'm'),
        'mass_kg': _value(spec.mass, 'kg'),
        'friction': _value(spec.friction, '1', 'estimated', FRICTION_NOTE),
    }


def environment_declaration(force_n: Sequence[float]) -> dict[str, object]:
    """Return the expected conditions of a load ``force_n`` (N, world frame)."""
    magnitude = math.sqrt(sum(f * f for f in force_n))
    direction = 'down' if force_n[2] < 0 and not (force_n[0] or force_n[1]) else 'lateral'
    return {
        'orientation': _value('upright', ''),
        'support': _value('anchored', ''),
        'expected_load_n': _value(round(magnitude, 6), 'N'),
        'expected_load_direction': _value(direction, ''),
        'expected_load_duration_s': _value(LOAD_DURATION_S, 's'),
    }


def object_provenance(name: str, split: str) -> dict[str, str]:
    """Return where the declaration of object ``name`` comes from."""
    catalogue = (
        'shared objects (published dimensions and mass; no friction)'
        if name in scenes.OBJECTS
        else 'object library v1 (grasping_simulation/config/object_library.yaml)'
    )
    return {
        'catalogue': catalogue,
        'split': split,
        'introduced_in': INTRODUCED[split],
        'kind': 'externally supplied task information, declared before the grasp',
    }


def build(version: int = 1) -> dict[str, object]:
    """Return the task inputs of every object and load of the version's splits (scenarios v2)."""
    number, splits = VERSIONS[version]
    scenario_set = load_scenarios(V2_SCENARIOS)
    split_of: dict[str, str] = {}
    loads: dict[str, Sequence[float]] = {}
    for split in splits:
        for scenario in scenario_set.scenarios(split):
            split_of.setdefault(scenario.object_name, split)
            loads[scenario.load.name] = scenario.load.force_n
    data: dict[str, object] = {
        'schema': SCHEMA,
        'version': number,
        'source': 'object catalogue (object library v1, shared objects) and the bench plan',
        'objects': {name: object_declaration(name) for name in sorted(split_of)},
        'loads': {name: environment_declaration(force) for name, force in sorted(loads.items())},
    }
    if version > 1:
        data['provenance'] = {
            name: object_provenance(name, split_of[name]) for name in sorted(split_of)
        }
    return data


@dataclass(frozen=True)
class TaskInputs:
    """The declared task inputs, by object and load."""

    objects: Mapping[str, Mapping[str, object]]
    loads: Mapping[str, Mapping[str, object]]
    version: str
    sha256: str
    source: str

    def context(
        self, trial_id: str, object_name: str, load_name: str, category: str | None
    ) -> TaskContext:
        """Return the task context of one trial (KeyError for an undeclared input)."""
        if object_name not in self.objects:
            raise KeyError(f'no task input declares object {object_name!r}')
        if load_name not in self.loads:
            raise KeyError(f'no task input declares load {load_name!r}')
        return TaskContext.from_mapping(
            {
                'trial_id': trial_id,
                'object_category': category,
                'release_after': False,
                'object': dict(self.objects[object_name]),
                'environment': dict(self.loads[load_name]),
            }
        )


def load_task_inputs(path: Path = DEFAULT_FILE) -> TaskInputs:
    """Load the task inputs and check every declaration."""
    raw = path.read_bytes()
    data = yaml.safe_load(raw)
    if not isinstance(data, dict) or data.get('schema') != SCHEMA:
        raise ValueError(f'{path}: schema must be {SCHEMA}')
    inputs = TaskInputs(
        objects=data['objects'],
        loads=data['loads'],
        version=str(data['version']),
        sha256=hashlib.sha256(raw).hexdigest(),
        source=str(path),
    )
    for name in inputs.objects:
        for load in inputs.loads:
            inputs.context('check', name, load, None)  # raises for a malformed declaration
    return inputs


def main(argv: Sequence[str] | None = None) -> int:
    """Write the task inputs file."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--output', type=Path, default=DEFAULT_FILE)
    parser.add_argument('--version', type=int, choices=sorted(VERSIONS), default=1)
    args = parser.parse_args(argv)
    header = (
        '# Task inputs of the experience collection (05B C11), written by task_inputs.py\n'
        '# from the object catalogue and the bench plan; see that module for what is\n'
        '# declared, estimated or unavailable, and why. Reviewed input: regenerate,\n'
        '# never hand-edit.\n'
    )
    if args.version > 1:
        header += (
            '# Version 2.0.0 (06A): version 1.0.0 unchanged plus the validation objects,\n'
            '# for E2; see provenance. The reserved split is never declared.\n'
        )
    text = yaml.safe_dump(build(args.version), sort_keys=True)
    args.output.write_text(header + text, encoding='utf-8')
    load_task_inputs(args.output)
    print(f'wrote {args.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

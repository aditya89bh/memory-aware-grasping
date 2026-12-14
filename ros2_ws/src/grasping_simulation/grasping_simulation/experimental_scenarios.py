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
Versioned experimental scenarios: object splits and test conditions.

A scenario file (``config/experimental_scenarios_v1.yaml``) fixes, for one
object library version:

- three disjoint object splits: ``development`` (for designing and tuning
  controllers), ``validation`` (for checking choices made on development,
  never for tuning) and ``reserved_evaluation`` (for the final comparison
  only: not to be run while controllers are designed or tuned);
- the evaluation conditions: grippers, placement repetitions with seeded
  offsets, support removal and the external loads applied for the
  retention test, with the retention criterion.

The split of the generated objects is computed from a seed (each family is
shuffled, then the families' objects are dealt to the splits in a fixed
pattern), and the resulting lists are frozen in the file; a test recomputes
them. The four original objects keep the roles they had in the frozen
conventional tuning: ``cylinder_d30`` and ``cylinder_d70`` development,
``cylinder_d50`` and ``cube_40`` validation (run only with the frozen
profile there, never tuned on). The file also records the SHA-256 of the
library manifest, so that a scenario version always means the same objects.

Expanding the reserved split requires ``allow_reserved=True``. This module
has no ROS or MuJoCo dependency.

Version v2 (``config/experimental_scenarios_v2.yaml``, schema
``experimental-scenarios/2``) keeps v1's library, splits and conditions and
adds the evaluation support (``support``: the anchored removable support),
the retention rule (criterion v2 thresholds) and ``exclusions``: objects
that stay in their split but have no scenarios, each with a reason.
``DEFAULT_FILE`` stays v1, so that the v1 benchmarks reproduce.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
import hashlib
from pathlib import Path
import random
from typing import Any

import numpy as np
import yaml

SCHEMA = 'experimental-scenarios/1'
SCHEMA_V2 = 'experimental-scenarios/2'
SPLITS = ('development', 'validation', 'reserved_evaluation')
PACKAGE = Path(__file__).resolve().parents[1]
DEFAULT_FILE = PACKAGE / 'config' / 'experimental_scenarios_v1.yaml'
V2_FILE = PACKAGE / 'config' / 'experimental_scenarios_v2.yaml'


@dataclass(frozen=True)
class Load:
    """An external force on the object during the retention test (world frame)."""

    name: str
    force_n: tuple[float, float, float]
    reference: bool  # the retention criterion's own load
    # About the object's centre of mass, world frame. Zero for every load of
    # a scenario file; only the targeted sensor validation (05C) sets one.
    torque_nm: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Scenario:
    """One evaluation run: an object in a gripper, placed, then loaded."""

    scenario_id: str
    split: str
    gripper: str
    object_name: str
    repetition: int
    offset_m: tuple[float, float]  # object placement offset in x and y
    load: Load


@dataclass(frozen=True)
class ScenarioSet:
    """A loaded scenario file."""

    version: str
    library_version: str
    library_manifest_sha256: str
    splits: Mapping[str, tuple[str, ...]]
    grippers: tuple[str, ...]
    repetitions: int
    seed: int
    max_offset_m: float
    retention: Mapping[str, float]
    loads: tuple[Load, ...]
    assignment: Mapping[str, Any]
    support: str = 'free'  # scenes.SUPPORTS: the removable support's behaviour
    retention_rule: str = 'evaluator-retention/1'
    # Objects kept in their split but without scenarios, with the reason.
    exclusions: Mapping[str, str] = field(default_factory=dict)

    def split_of(self, object_name: str) -> str:
        """Return the split ``object_name`` belongs to."""
        for split, names in self.splits.items():
            if object_name in names:
                return split
        raise KeyError(object_name)

    def offsets(self, gripper: str, object_name: str) -> list[tuple[float, float]]:
        """Return reproducible placement offsets, the first one zero."""
        key = f'{self.seed}/{gripper}/{object_name}'.encode()
        rng = np.random.default_rng(int.from_bytes(hashlib.sha256(key).digest()[:8], 'big'))
        offsets = [(0.0, 0.0)]
        for _ in range(self.repetitions - 1):
            x, y = rng.uniform(-self.max_offset_m, self.max_offset_m, size=2)
            offsets.append((round(float(x), 6), round(float(y), 6)))
        return offsets

    def scenarios(self, split: str, allow_reserved: bool = False) -> list[Scenario]:
        """Return the scenarios of one split; the reserved split only on request."""
        if split not in SPLITS:
            raise ValueError(f'unknown split {split!r}; choose one of {list(SPLITS)}')
        if split == 'reserved_evaluation' and not allow_reserved:
            raise PermissionError(
                'the reserved evaluation split is for the final comparison only; '
                'pass allow_reserved=True to expand it'
            )
        result = []
        for gripper in self.grippers:
            for object_name in self.splits[split]:
                if object_name in self.exclusions:
                    continue
                for repetition, offset in enumerate(self.offsets(gripper, object_name)):
                    for load in self.loads:
                        scenario_id = (
                            f'{self.version}/{gripper}/{object_name}/r{repetition}/{load.name}'
                        )
                        result.append(
                            Scenario(
                                scenario_id, split, gripper, object_name, repetition, offset, load
                            )
                        )
        return result


def assign_splits(
    families: Mapping[str, Sequence[str]], seed: int, pattern: Sequence[str]
) -> dict[str, list[str]]:
    """
    Deal generated objects to the splits, reproducibly.

    Each family's objects (sorted, then shuffled with a seed derived from
    ``seed`` and the family name) are taken family by family (families in
    name order) and dealt to the splits following ``pattern`` cyclically, so
    that small families are spread over the splits too.
    """
    unknown = set(pattern) - set(SPLITS)
    if unknown:
        raise ValueError(f'unknown splits in the pattern: {sorted(unknown)}')
    order: list[str] = []
    for family in sorted(families):
        names = sorted(families[family])
        random.Random(f'{seed}/{family}').shuffle(names)
        order.extend(names)
    splits: dict[str, list[str]] = {split: [] for split in SPLITS}
    for index, name in enumerate(order):
        splits[pattern[index % len(pattern)]].append(name)
    return {split: sorted(names) for split, names in splits.items()}


def load_scenarios(path: Path = DEFAULT_FILE) -> ScenarioSet:
    """Load and check the scenario file at ``path``."""
    document = yaml.safe_load(path.read_text(encoding='utf-8'))
    schema = document.get('schema')
    if schema not in (SCHEMA, SCHEMA_V2):
        raise ValueError(f'{path}: schema must be {SCHEMA!r} or {SCHEMA_V2!r}, got {schema!r}')
    splits = {split: tuple(document['splits'][split]) for split in SPLITS}
    every = [name for names in splits.values() for name in names]
    duplicated = sorted({name for name in every if every.count(name) > 1})
    if duplicated:
        raise ValueError(f'{path}: objects in more than one split: {duplicated}')
    loads = tuple(
        Load(
            str(name),
            (float(load['force_n'][0]), float(load['force_n'][1]), float(load['force_n'][2])),
            bool(load.get('reference', False)),
        )
        for name, load in document['loads'].items()
    )
    if sum(load.reference for load in loads) != 1:
        raise ValueError(f'{path}: exactly one load must be the reference load')
    library = document['object_library']
    placement = document['placement']
    extra: dict[str, Any] = {}
    if schema == SCHEMA_V2:
        exclusions = {str(name): str(reason) for name, reason in document['exclusions'].items()}
        unknown = sorted(set(exclusions) - set(every))
        if unknown:
            raise ValueError(f'{path}: excluded objects in no split: {unknown}')
        extra = {
            'support': str(document['support']),
            'retention_rule': str(document['retention_rule']),
            'exclusions': exclusions,
        }
    return ScenarioSet(
        version=str(document['version']),
        library_version=str(library['version']),
        library_manifest_sha256=str(library['manifest_sha256']),
        splits=splits,
        grippers=tuple(document['grippers']),
        repetitions=int(placement['repetitions']),
        seed=int(placement['seed']),
        max_offset_m=float(placement['max_offset_m']),
        retention={key: float(value) for key, value in document['retention'].items()},
        loads=loads,
        assignment=document['assignment'],
        **extra,
    )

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
The memory-aware selection configuration (05A C11-C17).

Loaded from ``config/memory_selection.yaml`` (see its header): schema
``memory-selection-config/1``, a version, a status (``provisional`` until
reviewed; ``provisionally_frozen`` once declared for the experiment and
pending its final approval; ``frozen`` once approved; nothing in it is
tuned) and the file's SHA-256, all recorded
with every memory decision. This module checks the file strictly:
unknown keys, missing sections, weights not summing to one, non-positive
scales and attributes the experiences cannot provide are refused.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, replace
import hashlib
import math
from pathlib import Path

from grasping_control.memory.context import PRE_GRASP_ENVIRONMENT, PRE_GRASP_OBJECT
from grasping_control.memory.parameters import RECOMMENDABLE
import yaml

SCHEMA = 'memory-selection-config/1'
CONFIG_FILE = 'memory_selection.yaml'
STATUSES = ('provisional', 'provisionally_frozen', 'frozen')
KINDS = ('numeric', 'categorical', 'expected_load')
# The approved similarity weights (05A C11); the file must state exactly these.
APPROVED_WEIGHTS = {
    'grip_width_m': 0.25,
    'mass_kg': 0.20,
    'friction': 0.20,
    'shape': 0.15,
    'expected_load': 0.10,
    'material': 0.05,
    'category': 0.05,
}
# The approved eligibility gates (05A C14); the file must state exactly these.
APPROVED_GATES = {
    'min_similarity': 0.75,
    'min_coverage': 0.70,
    'min_confirmed_successes': 3,
    'initial_effort_band': 0.20,
}

# The recommendable parameters with an approved bound (05A C17).
APPROVED_BOUNDED = ('initial_effort',)
SELECTION_METHODS = ('similarity_weighted_medoid',)


class SelectionConfigError(ValueError):
    """The selection configuration is malformed."""


@dataclass(frozen=True)
class AttributeSpec:
    """How one weighted attribute is compared."""

    name: str
    kind: str
    context: str  # object or environment
    weight: float
    unit: str = ''
    scale: float | None = None

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'name': self.name,
            'kind': self.kind,
            'context': self.context,
            'weight': self.weight,
            'unit': self.unit,
            'scale': self.scale,
        }


@dataclass(frozen=True)
class SelectionConfig:
    """The checked selection configuration."""

    version: str
    status: str
    attributes: tuple[AttributeSpec, ...]
    k: int
    eligibility: Mapping[str, float]
    method: str
    distance_scales: Mapping[str, float]
    conflict_radius: float
    bounded: tuple[str, ...]
    sha256: str = ''
    source: str = ''
    schema: str = SCHEMA

    def identity(self) -> dict[str, str]:
        """Return what a decision records about the configuration."""
        return {
            'schema': self.schema,
            'version': self.version,
            'status': self.status,
            'sha256': self.sha256,
        }


def load_selection_config(path: Path | None = None) -> SelectionConfig:
    """Load and check the configuration (default: the installed file)."""
    path = path or _default_path()
    raw = path.read_bytes()
    config = parse_selection_config(yaml.safe_load(raw))
    return replace(config, sha256=hashlib.sha256(raw).hexdigest(), source=str(path))


def parse_selection_config(data: object) -> SelectionConfig:
    """Return the checked configuration of ``data`` (a parsed file)."""
    data = _mapping(
        data,
        'the configuration',
        {
            'schema',
            'version',
            'status',
            'similarity',
            'retrieval',
            'eligibility',
            'selection',
            'negative_evidence',
            'constraints',
        },
    )
    if data.get('schema') != SCHEMA:
        raise SelectionConfigError(f'schema must be {SCHEMA!r}, not {data.get("schema")!r}')
    if not isinstance(data.get('version'), str) or not data['version']:
        raise SelectionConfigError('version is required')
    if data.get('status') not in STATUSES:
        raise SelectionConfigError(f'status must be one of {STATUSES}')
    similarity = _mapping(data.get('similarity'), 'similarity', {'weights', 'attributes'})
    weights = _mapping(similarity.get('weights'), 'similarity.weights', set(APPROVED_WEIGHTS))
    specs = _mapping(similarity.get('attributes'), 'similarity.attributes', set(APPROVED_WEIGHTS))
    if set(weights) != set(APPROVED_WEIGHTS) or set(specs) != set(APPROVED_WEIGHTS):
        raise SelectionConfigError(
            f'similarity weights and attributes are exactly {sorted(APPROVED_WEIGHTS)}'
        )
    for name, approved in APPROVED_WEIGHTS.items():
        if _number(weights[name], f'weight {name}') != approved:
            raise SelectionConfigError(
                f'weight {name} is {weights[name]}; the approved weight is {approved}'
            )
    attributes = tuple(
        _attribute(name, specs[name], _number(weights[name], name)) for name in APPROVED_WEIGHTS
    )
    if not math.isclose(sum(a.weight for a in attributes), 1.0):
        raise SelectionConfigError('the weights sum to 1')
    retrieval = _mapping(data.get('retrieval'), 'retrieval', {'k'})
    k = retrieval.get('k')
    if isinstance(k, bool) or not isinstance(k, int) or k <= 0:
        raise SelectionConfigError('retrieval.k is a positive integer')
    gates = _mapping(data.get('eligibility'), 'eligibility', set(APPROVED_GATES))
    if set(gates) != set(APPROVED_GATES):
        raise SelectionConfigError(f'eligibility states exactly {sorted(APPROVED_GATES)}')
    for name, approved in APPROVED_GATES.items():
        if _number(gates[name], f'eligibility {name}') != approved:
            raise SelectionConfigError(
                f'eligibility {name} is {gates[name]}; the approved value is {approved}'
            )
    eligibility = {name: float(str(gates[name])) for name in APPROVED_GATES}
    selection = _mapping(data.get('selection'), 'selection', {'method', 'distance_scales'})
    if selection.get('method') not in SELECTION_METHODS:
        raise SelectionConfigError(f'selection.method must be one of {SELECTION_METHODS}')
    scales = _mapping(
        selection.get('distance_scales'), 'selection.distance_scales', set(RECOMMENDABLE)
    )
    if set(scales) != set(RECOMMENDABLE):
        raise SelectionConfigError(
            f'selection.distance_scales states exactly {sorted(RECOMMENDABLE)}'
        )
    distance_scales = {}
    for name in RECOMMENDABLE:
        distance_scales[name] = _number(scales[name], f'distance scale {name}')
        if distance_scales[name] <= 0:
            raise SelectionConfigError(f'distance scale {name}: the scale is positive')
    negative = _mapping(data.get('negative_evidence'), 'negative_evidence', {'conflict_radius'})
    radius = _number(negative.get('conflict_radius'), 'negative_evidence.conflict_radius')
    if radius < 0:
        raise SelectionConfigError('negative_evidence.conflict_radius is not negative')
    constraints = _mapping(data.get('constraints'), 'constraints', {'bounded'})
    bounded = constraints.get('bounded')
    if not isinstance(bounded, list) or not all(isinstance(b, str) for b in bounded):
        raise SelectionConfigError('constraints.bounded is a list of parameter names')
    unapproved = sorted(set(bounded) - set(APPROVED_BOUNDED))
    if unapproved or len(set(bounded)) != len(bounded):
        raise SelectionConfigError(
            f'constraints.bounded: {unapproved or bounded} have no approved bound '
            f'(approved: {list(APPROVED_BOUNDED)})'
        )
    return SelectionConfig(
        str(data['version']),
        str(data['status']),
        attributes,
        k,
        eligibility,
        str(selection['method']),
        distance_scales,
        radius,
        tuple(str(b) for b in bounded),
    )


def _attribute(name: str, spec: object, weight: float) -> AttributeSpec:
    entry = _mapping(spec, f'attribute {name}', {'kind', 'context', 'unit', 'scale'})
    kind, context = entry.get('kind'), entry.get('context')
    if kind not in KINDS:
        raise SelectionConfigError(f'{name}: kind must be one of {KINDS}')
    if context not in ('object', 'environment'):
        raise SelectionConfigError(f'{name}: context is object or environment')
    known = PRE_GRASP_OBJECT if context == 'object' else PRE_GRASP_ENVIRONMENT
    needed = ('expected_load_n', 'expected_load_direction') if kind == 'expected_load' else (name,)
    if any(n not in known for n in needed):
        raise SelectionConfigError(f'{name}: not a pre-grasp {context} attribute')
    if kind == 'categorical':
        if 'unit' in entry or 'scale' in entry:
            raise SelectionConfigError(f'{name}: a categorical attribute has no unit or scale')
        return AttributeSpec(name, kind, str(context), weight)
    unit = entry.get('unit')
    if not isinstance(unit, str) or not unit:
        raise SelectionConfigError(f'{name}: a numeric attribute states its unit')
    scale = _number(entry.get('scale'), f'{name} scale')
    if scale <= 0:
        raise SelectionConfigError(f'{name}: the scale is positive')
    return AttributeSpec(name, kind, str(context), weight, unit, scale)


def _mapping(value: object, where: str, allowed: set[str]) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise SelectionConfigError(f'{where} must be a mapping')
    unknown = sorted(set(map(str, value)) - allowed)
    if unknown:
        raise SelectionConfigError(f'{where}: unknown keys {unknown}')
    return value


def _number(value: object, where: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SelectionConfigError(f'{where} must be a number')
    number = float(value)
    if not math.isfinite(number):
        raise SelectionConfigError(f'{where} must be finite')
    return number


def _default_path() -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('grasping_control')) / 'config' / CONFIG_FILE

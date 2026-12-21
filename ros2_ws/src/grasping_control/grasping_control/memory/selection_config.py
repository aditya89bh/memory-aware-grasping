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

Schema ``memory-selection-config/2`` (06B C04, ``memory_selection_v2.yaml``)
keeps the similarity, k, the gates, the medoid and the conflict radius
of schema 1 and replaces the relative initial-effort band by **separate,
explicit bounds** for the initial and the target holding effort, per
gripper and in native units (``EffortBounds``). Each bound states the
evidence it rests on; a bound may be **disabled**, with the missing
evidence stated, and the parameter then keeps the baseline value.
Schema 1 files (1.0.0) load and behave exactly as before.

Schema ``memory-selection-config/3`` (06B step 3, ``memory_selection_v3.yaml``)
is schema 2 plus a ``hold_rule`` section (``HoldRule``): the declared rule
of the separate holding-effort decision (``grasping_control.memory.hold``),
with its own similarity and coverage gates and the number of hold sweeps
it consults. A schema 3 file must enable the holding-effort bound.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field, replace
import hashlib
import math
from pathlib import Path

from grasping_control.memory.context import PRE_GRASP_ENVIRONMENT, PRE_GRASP_OBJECT
from grasping_control.memory.parameters import RECOMMENDABLE
import yaml

SCHEMA = 'memory-selection-config/1'
SCHEMA_2 = 'memory-selection-config/2'
SCHEMA_3 = 'memory-selection-config/3'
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
# Schema 2: the gates without the relative band, and the effort parameters
# that carry explicit bounds (every other recommendable parameter keeps
# the baseline value).
GATES_2 = ('min_similarity', 'min_coverage', 'min_confirmed_successes')
BOUNDABLE_2 = ('initial_effort', 'hold_effort')
STATUSES_2 = ('development', 'provisionally_frozen', 'frozen')
SELECTION_METHODS = ('similarity_weighted_medoid',)
HOLD_METHODS = ('lowest_sufficient_hold',)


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
class EffortRange:
    """A validated effort range of one gripper, in its native unit."""

    unit: str
    minimum: float
    maximum: float

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {'unit': self.unit, 'min': self.minimum, 'max': self.maximum}


@dataclass(frozen=True)
class EffortBounds:
    """The bound of one effort parameter (schema 2), or why it is disabled."""

    name: str
    enabled: bool
    evidence: str  # what the bound rests on, or the missing evidence
    ranges: Mapping[str, EffortRange]  # gripper -> range (empty when disabled)

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'name': self.name,
            'enabled': self.enabled,
            'evidence': self.evidence,
            'ranges': {g: r.to_dict() for g, r in self.ranges.items()},
        }


@dataclass(frozen=True)
class HoldRule:
    """The declared holding-effort rule (schema 3)."""

    method: str
    min_similarity: float
    min_coverage: float
    sweeps: int  # the nearest complete hold sweeps consulted
    min_sweeps: int  # fewer complete sweeps: the decision abstains

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'method': self.method,
            'min_similarity': self.min_similarity,
            'min_coverage': self.min_coverage,
            'sweeps': self.sweeps,
            'min_sweeps': self.min_sweeps,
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
    # Schema 2 only: the explicit effort bounds (empty for schema 1).
    bounds: Mapping[str, EffortBounds] = field(default_factory=dict)
    # Schema 3 only: the holding-effort rule (None: no holding-effort decision).
    hold: HoldRule | None = None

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
    if isinstance(data, Mapping) and data.get('schema') == SCHEMA_3:
        return _parse_3(data)
    if isinstance(data, Mapping) and data.get('schema') == SCHEMA_2:
        return _parse_2(data)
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


def _common(
    data: Mapping[str, object],
) -> tuple[tuple[AttributeSpec, ...], int, str, dict[str, float], float]:
    """Return the similarity, k, method, scales and radius (shared by both schemas)."""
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
    retrieval = _mapping(data.get('retrieval'), 'retrieval', {'k'})
    k = retrieval.get('k')
    if isinstance(k, bool) or not isinstance(k, int) or k <= 0:
        raise SelectionConfigError('retrieval.k is a positive integer')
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
    return attributes, k, str(selection['method']), distance_scales, radius


def _parse_2(data: Mapping[str, object]) -> SelectionConfig:
    """Return the checked schema 2 configuration (separate effort bounds)."""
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
    if not isinstance(data.get('version'), str) or not data['version']:
        raise SelectionConfigError('version is required')
    if data.get('status') not in STATUSES_2:
        raise SelectionConfigError(f'status must be one of {STATUSES_2}')
    attributes, k, method, distance_scales, radius = _common(data)
    gates = _mapping(data.get('eligibility'), 'eligibility', set(GATES_2))
    if set(gates) != set(GATES_2):
        raise SelectionConfigError(f'eligibility states exactly {sorted(GATES_2)}')
    for name in GATES_2:
        if _number(gates[name], f'eligibility {name}') != APPROVED_GATES[name]:
            raise SelectionConfigError(
                f'eligibility {name} is {gates[name]}; the approved value is '
                f'{APPROVED_GATES[name]}'
            )
    eligibility = {name: float(str(gates[name])) for name in GATES_2}
    constraints = _mapping(data.get('constraints'), 'constraints', set(BOUNDABLE_2))
    if set(constraints) != set(BOUNDABLE_2):
        raise SelectionConfigError(f'constraints states exactly {sorted(BOUNDABLE_2)}')
    bounds = {name: _bounds(name, constraints[name]) for name in BOUNDABLE_2}
    return SelectionConfig(
        str(data['version']),
        str(data['status']),
        attributes,
        k,
        eligibility,
        method,
        distance_scales,
        radius,
        tuple(name for name in BOUNDABLE_2 if bounds[name].enabled),
        schema=SCHEMA_2,
        bounds=bounds,
    )


def _parse_3(data: Mapping[str, object]) -> SelectionConfig:
    """Return the checked schema 3 configuration (schema 2 plus the hold rule)."""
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
            'hold_rule',
        },
    )
    rest = {key: value for key, value in data.items() if key != 'hold_rule'}
    config = _parse_2(rest)
    if not config.bounds['hold_effort'].enabled:
        raise SelectionConfigError('schema 3 enables the hold_effort bound')
    entry = _mapping(
        data.get('hold_rule'),
        'hold_rule',
        {'method', 'min_similarity', 'min_coverage', 'sweeps', 'min_sweeps'},
    )
    if entry.get('method') not in HOLD_METHODS:
        raise SelectionConfigError(f'hold_rule.method must be one of {HOLD_METHODS}')
    similarity = _number(entry.get('min_similarity'), 'hold_rule.min_similarity')
    coverage = _number(entry.get('min_coverage'), 'hold_rule.min_coverage')
    if not (0 < similarity <= 1 and 0 < coverage <= 1):
        raise SelectionConfigError('hold_rule: the gates are in (0, 1]')
    sweeps, least = entry.get('sweeps'), entry.get('min_sweeps')
    for name, value in (('sweeps', sweeps), ('min_sweeps', least)):
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise SelectionConfigError(f'hold_rule.{name} is a positive integer')
    assert isinstance(sweeps, int) and isinstance(least, int)
    if least > sweeps:
        raise SelectionConfigError('hold_rule: min_sweeps <= sweeps')
    rule = HoldRule(str(entry['method']), similarity, coverage, sweeps, least)
    return replace(config, schema=SCHEMA_3, hold=rule)


def _bounds(name: str, value: object) -> EffortBounds:
    entry = _mapping(value, f'constraints.{name}', {'enabled', 'evidence', 'ranges'})
    enabled, evidence = entry.get('enabled'), entry.get('evidence')
    if not isinstance(enabled, bool):
        raise SelectionConfigError(f'constraints.{name}.enabled is true or false')
    if not isinstance(evidence, str) or not evidence.strip():
        raise SelectionConfigError(
            f'constraints.{name}.evidence states the evidence (or the missing evidence)'
        )
    if not enabled:
        if 'ranges' in entry:
            raise SelectionConfigError(f'constraints.{name}: a disabled bound has no ranges')
        return EffortBounds(name, False, evidence.strip(), {})
    raw = entry.get('ranges')
    if not isinstance(raw, Mapping) or not raw:
        raise SelectionConfigError(f'constraints.{name}.ranges names each gripper')
    ranges = {}
    for gripper, spec in raw.items():
        r = _mapping(spec, f'constraints.{name}.ranges.{gripper}', {'unit', 'min', 'max'})
        unit = r.get('unit')
        if not isinstance(unit, str) or not unit:
            raise SelectionConfigError(f'constraints.{name}.{gripper}: the native unit is stated')
        low = _number(r.get('min'), f'constraints.{name}.{gripper}.min')
        high = _number(r.get('max'), f'constraints.{name}.{gripper}.max')
        if not 0 < low <= high:
            raise SelectionConfigError(f'constraints.{name}.{gripper}: 0 < min <= max')
        ranges[str(gripper)] = EffortRange(unit, low, high)
    return EffortBounds(name, True, evidence.strip(), ranges)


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

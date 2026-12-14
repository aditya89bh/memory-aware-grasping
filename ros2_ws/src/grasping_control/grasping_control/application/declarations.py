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
Declared task context: what a task states before the grasp (05A C01, C02).

**Object (C01).** A task may declare the object's shape, dimensions, the
intended gripping width, its mass, its material and a surface friction
estimate (``ObjectDeclaration``, ``object-declaration/1``).

**Environment (C02).** A task may declare the object's orientation, what
supports it before the grasp and the external load it *expects* the grasp
to meet: magnitude, direction and duration (``EnvironmentDeclaration``,
``environment-declaration/1``). An expectation is not a measurement: the
expected load can only be declared or estimated, and the load actually
acting (``measured_load_n``) only measured. No load sensor exists in the
application, so the measured load stays unavailable; it is never filled
from the simulator's applied wrench or the evaluator.

Every attribute is a ``ContextValue`` with an explicit source, unit and
note: ``declared`` (stated by the task), ``estimated`` (an upstream
estimate; the note names the estimator), ``measured`` (an upstream
measurement before the grasp; the note names the instrument) or
``unavailable`` (not known; never a default and never read from the
simulator, the evaluator or a scenario's name). Units are fixed per
attribute (``Spec``); another unit is refused, never converted.
``friction`` is a coefficient for a named pair of surfaces, so its note
must name the pair; it is not a material constant.

A declaration is data about the task. The conventional and adaptive
policies record it with the trial and make no decision from it.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
import math
import re
from typing import ClassVar, Self

from grasping_control.attributes import (
    ContextSource,
    ContextValue,
    unavailable,
)

OBJECT_SCHEMA = 'object-declaration/1'
ENVIRONMENT_SCHEMA = 'environment-declaration/1'
NOT_DECLARED = 'not declared by the task'
_IDENTIFIER = re.compile(r'^[a-z][a-z0-9_]*$')
_D, _E, _M = ContextSource.DECLARED, ContextSource.ESTIMATED, ContextSource.MEASURED


class DeclarationError(ValueError):
    """A declared attribute is malformed, in another unit or contradicts its source."""


@dataclass(frozen=True)
class Spec:
    """What one attribute accepts."""

    unit: str  # canonical unit: '' categorical, '1' dimensionless
    sources: tuple[ContextSource, ...] = (_D, _E, _M)
    vocabulary: tuple[str, ...] = ()  # categorical values allowed ('' : any identifier)
    allow_zero: bool = False  # numeric: zero allowed (else strictly positive)
    note_required: str = ''  # why a note is required for any available value

    @property
    def numeric(self) -> bool:
        """Return whether the attribute is a number."""
        return bool(self.unit)


OBJECT_SPECS: Mapping[str, Spec] = {
    'shape': Spec('', vocabulary=('cylinder', 'box', 'sphere', 'prism', 'irregular')),
    'width_m': Spec('m'),  # extent across the gripping direction as the object stands
    'depth_m': Spec('m'),
    'height_m': Spec('m'),
    'grip_width_m': Spec('m'),  # intended width between the fingers at the grasp
    'mass_kg': Spec('kg'),
    'material': Spec(''),
    'friction': Spec('1', note_required='the surface pair'),
}
ENVIRONMENT_SPECS: Mapping[str, Spec] = {
    'orientation': Spec('', vocabulary=('upright', 'on_side', 'inverted')),
    'support': Spec(''),  # e.g. removable, anchored, fixture, none
    'expected_load_n': Spec('N', sources=(_D, _E), allow_zero=True),
    'expected_load_direction': Spec(
        '', sources=(_D, _E), vocabulary=('down', 'up', 'lateral', 'none')
    ),
    'expected_load_duration_s': Spec('s', sources=(_D, _E)),
    'measured_load_n': Spec('N', sources=(_M,), allow_zero=True),
}
OBJECT_FIELDS = tuple(OBJECT_SPECS)
ENVIRONMENT_FIELDS = tuple(ENVIRONMENT_SPECS)
UNITS: Mapping[str, str] = {n: s.unit for n, s in {**OBJECT_SPECS, **ENVIRONMENT_SPECS}.items()}
SHAPES = OBJECT_SPECS['shape'].vocabulary
LOAD_DIRECTIONS = ENVIRONMENT_SPECS['expected_load_direction'].vocabulary


def checked_value(
    name: str, spec: Spec, value: object, unit: str, source: str, note: str
) -> ContextValue:
    """Return the checked context value of attribute ``name`` under ``spec``."""
    try:
        origin = ContextSource(source)
    except ValueError as error:
        raise DeclarationError(f'{name}: unknown source {source!r}') from error
    if origin is ContextSource.UNAVAILABLE:
        if value is not None:
            raise DeclarationError(f'{name}: an unavailable attribute has no value')
        return unavailable(note or NOT_DECLARED)
    if origin not in spec.sources:
        allowed = [s.value for s in spec.sources]
        raise DeclarationError(f'{name}: source {source!r} is not one of {allowed}')
    if origin is not ContextSource.DECLARED and not note:
        raise DeclarationError(f'{name}: a {origin.value} value needs a note naming its origin')
    if spec.note_required and not note:
        raise DeclarationError(f'{name}: the note must name {spec.note_required}')
    if unit != spec.unit:
        raise DeclarationError(
            f'{name}: unit {unit!r} is not {spec.unit!r} (units are never converted)'
        )
    if spec.numeric:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise DeclarationError(f'{name}: {value!r} is not a number')
        number = float(value)
        if not math.isfinite(number) or number < 0.0 or (number == 0.0 and not spec.allow_zero):
            limit = 'non-negative' if spec.allow_zero else 'positive'
            raise DeclarationError(f'{name}: {value!r} must be finite and {limit}')
        return ContextValue(origin, number, unit, note)
    if not isinstance(value, str) or not _IDENTIFIER.match(value):
        raise DeclarationError(f'{name}: {value!r} is not a lower-case identifier')
    if spec.vocabulary and value not in spec.vocabulary:
        raise DeclarationError(f'{name}: {value!r} is not one of {spec.vocabulary}')
    return ContextValue(origin, value, unit, note)


def declared_value(
    name: str, value: object, unit: str, source: str = 'declared', note: str = ''
) -> ContextValue:
    """Return the checked context value of object or environment attribute ``name``."""
    specs = {**OBJECT_SPECS, **ENVIRONMENT_SPECS}
    if name not in specs:
        raise DeclarationError(f'unknown attribute {name!r}; known: {sorted(specs)}')
    return checked_value(name, specs[name], value, unit, source, note)


@dataclass(frozen=True)
class Declaration:
    """A set of declared attributes; every attribute present, each checked."""

    SCHEMA: ClassVar[str] = ''
    SPECS: ClassVar[Mapping[str, Spec]] = {}

    attributes: Mapping[str, ContextValue] = field(default_factory=dict)

    def __post_init__(self) -> None:
        """Fill absent attributes as unavailable; check every value."""
        if not self.attributes:
            object.__setattr__(
                self, 'attributes', {n: unavailable(NOT_DECLARED) for n in self.SPECS}
            )
        if set(self.attributes) != set(self.SPECS):
            raise DeclarationError(
                f'{self.SCHEMA}: attributes {sorted(self.attributes)} are not {sorted(self.SPECS)}'
            )
        for name, value in self.attributes.items():
            spec = self.SPECS[name]
            checked_value(
                name,
                spec,
                value.value,
                value.unit if value.available else spec.unit,
                value.source.value,
                value.note,
            )
        self._check()

    def _check(self) -> None:
        """Check relations between attributes (none by default)."""

    def get(self, name: str) -> ContextValue:
        """Return attribute ``name``."""
        return self.attributes[name]

    def available(self) -> tuple[str, ...]:
        """Return the names of the attributes that are known, in declaration order."""
        return tuple(n for n in self.SPECS if self.attributes[n].available)

    def to_record(self) -> dict[str, object]:
        """Return the JSON-compatible form (schema, then attribute -> value)."""
        return {
            'schema': self.SCHEMA,
            'attributes': {n: self.attributes[n].to_dict() for n in self.SPECS},
        }

    @classmethod
    def from_mapping(cls, data: Mapping[str, object]) -> Self:
        """
        Build from task inputs: attribute -> {value, unit[, source][, note]}.

        Attributes not given are unavailable. Raise DeclarationError for an
        unknown attribute, a missing unit, another unit or a malformed value.
        """
        if not isinstance(data, Mapping):
            raise DeclarationError(f'{cls.SCHEMA}: expected a mapping of attributes')
        unknown = sorted(set(data) - set(cls.SPECS))
        if unknown:
            raise DeclarationError(f'{cls.SCHEMA}: unknown attributes {unknown}')
        values = {name: unavailable(NOT_DECLARED) for name in cls.SPECS}
        for name, entry in data.items():
            if not isinstance(entry, Mapping):
                raise DeclarationError(f'{name}: expected {{value, unit, source, note}}')
            extra = sorted(set(entry) - {'value', 'unit', 'source', 'note'})
            if extra:
                raise DeclarationError(f'{name}: unknown fields {extra}')
            if 'unit' not in entry:
                raise DeclarationError(f'{name}: a unit is required ({cls.SPECS[name].unit!r})')
            values[name] = checked_value(
                name,
                cls.SPECS[name],
                entry.get('value'),
                str(entry['unit']),
                str(entry.get('source', 'declared')),
                str(entry.get('note', '')),
            )
        return cls(values)

    @classmethod
    def from_record(cls, data: Mapping[str, object]) -> Self:
        """Return the declaration of :meth:`to_record`'s output."""
        if data.get('schema') != cls.SCHEMA:
            raise DeclarationError(
                f'declaration schema {data.get("schema")!r} is not {cls.SCHEMA}'
            )
        attributes = data.get('attributes')
        if not isinstance(attributes, Mapping):
            raise DeclarationError(f'{cls.SCHEMA}: attributes must be a mapping')
        try:
            values = {str(n): ContextValue.from_dict(v) for n, v in attributes.items()}
        except (ValueError, AttributeError) as error:
            raise DeclarationError(f'malformed {cls.SCHEMA}: {error}') from error
        return cls(values)


@dataclass(frozen=True)
class ObjectDeclaration(Declaration):
    """The object attributes a task declares (C01)."""

    SCHEMA: ClassVar[str] = OBJECT_SCHEMA
    SPECS: ClassVar[Mapping[str, Spec]] = OBJECT_SPECS


@dataclass(frozen=True)
class EnvironmentDeclaration(Declaration):
    """The environment and expected conditions a task declares (C02)."""

    SCHEMA: ClassVar[str] = ENVIRONMENT_SCHEMA
    SPECS: ClassVar[Mapping[str, Spec]] = ENVIRONMENT_SPECS

    def _check(self) -> None:
        """Require a zero expected load exactly when its direction is 'none'."""
        magnitude = self.attributes['expected_load_n']
        direction = self.attributes['expected_load_direction']
        if not (magnitude.available and direction.available):
            return
        if (magnitude.value == 0.0) != (direction.value == 'none'):
            raise DeclarationError(
                'expected_load_n and expected_load_direction disagree: a zero load has '
                "direction 'none' and only a zero load has it"
            )

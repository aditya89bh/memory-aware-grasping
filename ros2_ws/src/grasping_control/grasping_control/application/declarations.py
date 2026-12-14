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
Declared object context: what a task states about the object (05A C01).

A task may declare, before the grasp, what it knows about the object it
asks for: its shape, dimensions, the intended gripping width, its mass,
its material and a surface friction estimate. Every attribute is a
``ContextValue`` with an explicit source, unit and note:

- ``declared``: stated by the task (a catalogue entry, an order);
- ``estimated``: from an upstream estimate that can be wrong (the note
  names the estimator);
- ``measured``: from an upstream measurement made before the grasp (the
  note names the instrument);
- ``unavailable``: not known. An attribute the task does not declare is
  unavailable; nothing fills it from a default, the simulator, the
  evaluator or the scenario's name.

Units are fixed per attribute (``UNITS``); another unit is refused, never
converted silently. ``friction`` is a coefficient for a specified pair of
surfaces, so its note must name the pair; it is not a material constant.

A declaration is data about the task. No controller decision depends on
it in the conventional or adaptive policies; it is recorded with the
trial so that experiences can keep it.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
import math
import re

from grasping_control.attributes import (
    ContextSource,
    ContextValue,
    unavailable,
)

OBJECT_SCHEMA = 'object-declaration/1'

# Attribute -> canonical unit ('' for a categorical attribute, '1' for a
# dimensionless coefficient).
UNITS: Mapping[str, str] = {
    'shape': '',
    'width_m': 'm',  # extent across the gripping direction as the object stands
    'depth_m': 'm',
    'height_m': 'm',
    'grip_width_m': 'm',  # intended width between the fingers at the grasp
    'mass_kg': 'kg',
    'material': '',
    'friction': '1',  # coefficient for the named surface pair (note)
}
OBJECT_FIELDS = tuple(UNITS)
SHAPES = ('cylinder', 'box', 'sphere', 'prism', 'irregular')
PRE_GRASP_SOURCES = (ContextSource.DECLARED, ContextSource.ESTIMATED, ContextSource.MEASURED)
NOT_DECLARED = 'not declared by the task'
_IDENTIFIER = re.compile(r'^[a-z][a-z0-9_]*$')


class DeclarationError(ValueError):
    """A declared attribute is malformed, in another unit or contradicts its source."""


def declared_value(
    name: str, value: object, unit: str, source: str = 'declared', note: str = ''
) -> ContextValue:
    """Return the checked context value of attribute ``name``."""
    if name not in UNITS:
        raise DeclarationError(f'unknown object attribute {name!r}; known: {list(OBJECT_FIELDS)}')
    try:
        origin = ContextSource(source)
    except ValueError as error:
        raise DeclarationError(f'{name}: unknown source {source!r}') from error
    if origin is ContextSource.UNAVAILABLE:
        if value is not None:
            raise DeclarationError(f'{name}: an unavailable attribute has no value')
        return unavailable(note or NOT_DECLARED)
    if origin not in PRE_GRASP_SOURCES:
        raise DeclarationError(f'{name}: source {source!r} is not a pre-grasp source')
    if origin is not ContextSource.DECLARED and not note:
        raise DeclarationError(f'{name}: a {origin.value} value needs a note naming its origin')
    expected = UNITS[name]
    if unit != expected:
        raise DeclarationError(
            f'{name}: unit {unit!r} is not {expected!r} (units are never converted)'
        )
    if expected:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise DeclarationError(f'{name}: {value!r} is not a number')
        number = float(value)
        if not math.isfinite(number) or number <= 0.0:
            raise DeclarationError(f'{name}: {value!r} must be finite and positive')
        if name == 'friction' and not note:
            raise DeclarationError('friction: the note must name the surface pair')
        return ContextValue(origin, number, unit, note)
    if not isinstance(value, str) or not _IDENTIFIER.match(value):
        raise DeclarationError(f'{name}: {value!r} is not a lower-case identifier')
    if name == 'shape' and value not in SHAPES:
        raise DeclarationError(f'shape {value!r} is not one of {SHAPES}')
    return ContextValue(origin, value, unit, note)


@dataclass(frozen=True)
class ObjectDeclaration:
    """The object attributes a task declares; every attribute present."""

    attributes: Mapping[str, ContextValue] = field(
        default_factory=lambda: {name: unavailable(NOT_DECLARED) for name in OBJECT_FIELDS}
    )

    def __post_init__(self) -> None:
        """Require exactly the object attributes, each checked."""
        if set(self.attributes) != set(OBJECT_FIELDS):
            raise DeclarationError(
                f'object attributes {sorted(self.attributes)} are not {sorted(OBJECT_FIELDS)}'
            )
        for name, value in self.attributes.items():
            declared_value(
                name,
                value.value,
                value.unit if value.available else UNITS[name],
                value.source.value,
                value.note,
            )

    def get(self, name: str) -> ContextValue:
        """Return attribute ``name``."""
        return self.attributes[name]

    def available(self) -> tuple[str, ...]:
        """Return the names of the attributes that are known."""
        return tuple(n for n in OBJECT_FIELDS if self.attributes[n].available)

    def to_record(self) -> dict[str, object]:
        """Return the JSON-compatible form (schema, then attribute -> value)."""
        return {
            'schema': OBJECT_SCHEMA,
            'attributes': {n: self.attributes[n].to_dict() for n in OBJECT_FIELDS},
        }

    @classmethod
    def from_mapping(cls, data: Mapping[str, object]) -> ObjectDeclaration:
        """
        Build from task inputs: attribute -> {value, unit[, source][, note]}.

        Attributes not given are unavailable. Raise DeclarationError for an
        unknown attribute, a missing unit, another unit or a malformed value.
        """
        if not isinstance(data, Mapping):
            raise DeclarationError('object must be a mapping of attributes')
        unknown = sorted(set(data) - set(OBJECT_FIELDS))
        if unknown:
            raise DeclarationError(f'unknown object attributes {unknown}')
        values = {name: unavailable(NOT_DECLARED) for name in OBJECT_FIELDS}
        for name, entry in data.items():
            if not isinstance(entry, Mapping):
                raise DeclarationError(f'{name}: expected {{value, unit, source, note}}')
            extra = sorted(set(entry) - {'value', 'unit', 'source', 'note'})
            if extra:
                raise DeclarationError(f'{name}: unknown fields {extra}')
            if 'unit' not in entry:
                raise DeclarationError(f'{name}: a unit is required ({UNITS[name]!r})')
            values[name] = declared_value(
                name,
                entry.get('value'),
                str(entry['unit']),
                str(entry.get('source', 'declared')),
                str(entry.get('note', '')),
            )
        return cls(values)

    @classmethod
    def from_record(cls, data: Mapping[str, object]) -> ObjectDeclaration:
        """Return the declaration of :meth:`to_record`'s output."""
        if data.get('schema') != OBJECT_SCHEMA:
            raise DeclarationError(f'object declaration schema {data.get("schema")!r} unknown')
        attributes = data.get('attributes')
        if not isinstance(attributes, Mapping):
            raise DeclarationError('object declaration attributes must be a mapping')
        try:
            values = {str(n): ContextValue.from_dict(v) for n, v in attributes.items()}
        except (ValueError, AttributeError) as error:
            raise DeclarationError(f'malformed object declaration: {error}') from error
        return cls(values)

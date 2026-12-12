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
Context models of an experience: what was known, and how (C25).

Every context value states its **source**:

- ``declared``: stated by the task (for example the object category the
  task declared); not observed;
- ``measured``: from the application's own measurements (finger joint
  positions, the gateway's answers);
- ``estimated``: derived from measurements by a model that can be wrong
  (for example an aperture from a free-motion calibration while the
  fingers touch an object);
- ``unavailable``: not known to the application. The value is absent; it
  is never filled from the simulator, the evaluator or a default.

Simulator ground truth (the object's true dimensions, mass, friction or
pose, the applied load, the evaluator's classification) is not a source:
a context value cannot claim it, and the conversion (``conversion``)
never reads it.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import Enum
import math


class ContextError(ValueError):
    """A context value is incomplete or contradicts its source."""


class ContextSource(Enum):
    """How a context value is known."""

    DECLARED = 'declared'
    MEASURED = 'measured'
    ESTIMATED = 'estimated'
    UNAVAILABLE = 'unavailable'


ContextScalar = str | float | int | bool


@dataclass(frozen=True)
class ContextValue:
    """One context attribute: a value with its source, unit and note."""

    source: ContextSource
    value: ContextScalar | None = None
    unit: str = ''
    note: str = ''

    def __post_init__(self) -> None:
        """Require a value exactly when the source provides one."""
        if self.source is ContextSource.UNAVAILABLE:
            if self.value is not None:
                raise ContextError('an unavailable context value has no value')
            return
        if self.value is None:
            raise ContextError(f'a {self.source.value} context value needs a value')
        if isinstance(self.value, float) and not math.isfinite(self.value):
            raise ContextError('a context value must be finite')

    @property
    def available(self) -> bool:
        """Return whether the value is known (declared, measured or estimated)."""
        return self.source is not ContextSource.UNAVAILABLE

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'source': self.source.value,
            'value': self.value,
            'unit': self.unit,
            'note': self.note,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> ContextValue:
        """Return the value of :meth:`to_dict`'s output; raise ContextError if malformed."""
        if set(data) != {'source', 'value', 'unit', 'note'}:
            raise ContextError(f'context value fields {sorted(data)} are not the schema')
        try:
            source = ContextSource(data['source'])
        except ValueError as error:
            raise ContextError(f'unknown context source {data["source"]!r}') from error
        value = data['value']
        if value is not None and not isinstance(value, (str, float, int, bool)):
            raise ContextError('a context value is a string, number or boolean')
        return cls(source, value, str(data['unit']), str(data['note']))


UNAVAILABLE = ContextValue(ContextSource.UNAVAILABLE)


def unavailable(note: str = '') -> ContextValue:
    """Return an unavailable value with ``note`` (why it is not known)."""
    return ContextValue(ContextSource.UNAVAILABLE, note=note)


# The attributes an experience's object and environment contexts have.
# All are listed in every experience; unknown ones are unavailable, so that
# "not known" is explicit and never confused with "not recorded".
OBJECT_ATTRIBUTES = (
    'category',  # declared object category (the task's declaration)
    'width_m',  # object width
    'contact_aperture_m',  # finger aperture when the fingers settled on contact
    'mass_kg',
    'friction',
    'shape',
)
ENVIRONMENT_ATTRIBUTES = (
    'support',  # what supports the object before the grasp
    'external_load',  # loads acting on the object during the trial
    'execution',  # simulation or hardware
)


@dataclass(frozen=True)
class ContextModel:
    """A named set of context attributes, every attribute present."""

    attributes: Mapping[str, ContextValue] = field(default_factory=dict)
    names: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        """Require exactly the declared attribute names."""
        if set(self.attributes) != set(self.names):
            missing = sorted(set(self.names) - set(self.attributes))
            extra = sorted(set(self.attributes) - set(self.names))
            raise ContextError(f'context attributes missing {missing}, unexpected {extra}')

    def get(self, name: str) -> ContextValue:
        """Return attribute ``name``."""
        return self.attributes[name]

    def available(self) -> tuple[str, ...]:
        """Return the names of the known attributes, in declaration order."""
        return tuple(n for n in self.names if self.attributes[n].available)

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form (name -> value)."""
        return {n: self.attributes[n].to_dict() for n in self.names}


def object_context(**values: ContextValue) -> ContextModel:
    """Return an object context; attributes not given are unavailable."""
    return _model(OBJECT_ATTRIBUTES, values)


def environment_context(**values: ContextValue) -> ContextModel:
    """Return an environment context; attributes not given are unavailable."""
    return _model(ENVIRONMENT_ATTRIBUTES, values)


def context_from_dict(names: tuple[str, ...], data: Mapping[str, object]) -> ContextModel:
    """Return a context model from its JSON form; raise ContextError if malformed."""
    if not isinstance(data, Mapping):
        raise ContextError('a context is a mapping of attributes')
    values = {}
    for name, value in data.items():
        if not isinstance(value, Mapping):
            raise ContextError(f'context attribute {name!r} is not a mapping')
        values[str(name)] = ContextValue.from_dict(value)
    return ContextModel(values, names)


def _model(names: tuple[str, ...], values: Mapping[str, ContextValue]) -> ContextModel:
    unknown = sorted(set(values) - set(names))
    if unknown:
        raise ContextError(f'unknown context attributes {unknown}')
    return ContextModel({n: values.get(n, UNAVAILABLE) for n in names}, names)

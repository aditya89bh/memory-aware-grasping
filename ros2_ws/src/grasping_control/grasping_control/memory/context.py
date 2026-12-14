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

# The value types live in grasping_control.attributes (shared with the
# task declarations); they are re-exported here unchanged.
from grasping_control.attributes import (
    ContextError,
    ContextScalar,
    ContextSource,
    ContextValue,
    UNAVAILABLE,
    unavailable,
)

__all__ = [
    'ENVIRONMENT_ATTRIBUTES',
    'ENVIRONMENT_ATTRIBUTES_V1',
    'OBJECT_ATTRIBUTES',
    'OBJECT_ATTRIBUTES_V1',
    'PRE_GRASP_ENVIRONMENT',
    'PRE_GRASP_OBJECT',
    'UNAVAILABLE',
    'ContextError',
    'ContextModel',
    'ContextScalar',
    'ContextSource',
    'ContextValue',
    'context_from_dict',
    'environment_context',
    'object_context',
    'unavailable',
]

# The attributes an experience's object and environment contexts have
# (grasp-experience/2). All are listed in every experience; unknown ones are
# unavailable, so that "not known" is explicit and never confused with "not
# recorded". Except contact_aperture_m (measured during the grasp) and
# measured_load_n, every attribute is known before the grasp: it is what
# the task declared (application.declarations).
OBJECT_ATTRIBUTES = (
    'category',  # declared object category (the task's declaration)
    'shape',
    'width_m',  # object dimensions, as declared
    'depth_m',
    'height_m',
    'grip_width_m',  # width between the fingers' contact faces, as declared
    'mass_kg',
    'material',
    'friction',  # coefficient for a stated surface pair
    'contact_aperture_m',  # finger aperture when the fingers settled (during the grasp)
)
ENVIRONMENT_ATTRIBUTES = (
    'support',  # what supports the object before the grasp
    'orientation',  # the object's declared orientation
    'expected_load_n',  # external load the task expects (declared or estimated)
    'expected_load_direction',
    'expected_load_duration_s',
    'measured_load_n',  # a load the application measured (no sensor yet: unavailable)
    'execution',  # simulation or hardware
)
# The attributes are known before the grasp starts (may inform its parameters).
PRE_GRASP_OBJECT = tuple(n for n in OBJECT_ATTRIBUTES if n != 'contact_aperture_m')
PRE_GRASP_ENVIRONMENT = tuple(n for n in ENVIRONMENT_ATTRIBUTES if n != 'measured_load_n')

# grasp-experience/1 (kept to read and migrate stored version-1 experiences).
OBJECT_ATTRIBUTES_V1 = (
    'category',
    'width_m',
    'contact_aperture_m',
    'mass_kg',
    'friction',
    'shape',
)
ENVIRONMENT_ATTRIBUTES_V1 = ('support', 'external_load', 'execution')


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

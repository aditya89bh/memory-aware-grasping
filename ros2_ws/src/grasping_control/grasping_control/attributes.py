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
Values with a stated source, unit and note (05A C01; from 04C C25).

A ``ContextValue`` says how a value is known: ``declared`` (stated by a
task or deployment), ``measured`` (the application's own measurement),
``estimated`` (derived by a model that can be wrong) or ``unavailable``
(not known: no value, never a default). Task declarations and experience
contexts both use it; it reads nothing and depends on nothing.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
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

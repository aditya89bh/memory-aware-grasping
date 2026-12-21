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
Parameter constraints on a memory recommendation (05A C17).

A selected tuple (C15) that survived the negative evidence review (C16)
is checked against the validated limits before it can be recommended.
``config/memory_selection.yaml``, ``constraints``:

- A parameter in ``bounded`` (approved: only ``initial_effort``) may
  differ from the frozen baseline within its approved bound: within
  ±``initial_effort_band`` of the baseline's initial effort and within
  the baseline's effort range, in the baseline's native unit.
- Every other recommendable parameter (opening aperture, approach speed,
  closing speed, target holding effort) has no approved bound, so the
  baseline value is retained: the tuple must equal it.
- The approach margin is not recommendable: the tuple must equal it.
- The tuple's units must be the baseline's.

A tuple that fails any check is rejected whole and the decision falls
back to the baseline. It is never clipped or merged with baseline
values: the result would be a combination no trial ran. Only these
initial parameters are ever recommended; safety limits, adjustment
budgets, recovery and deadlines are outside the tuple and unchanged.

Under a schema 2 selection configuration (``memory_selection_v2.yaml``,
06B C04; ``memory-parameter-constraints/2``) the initial effort and the
target holding effort are bounded **separately**, each by its own
explicit range for the baseline's gripper, in the baseline's native
unit, intersected with the frozen effort range. A disabled bound (no
validated evidence) keeps the baseline value, as does every other
parameter. The tuple is still rejected whole, never clipped.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
import math

from grasping_control.memory.parameters import Baseline, ParameterTuple, RECOMMENDABLE
from grasping_control.memory.selection_config import EffortBounds, SelectionConfig

CONSTRAINTS_VERSION = 'memory-parameter-constraints/1'
CONSTRAINTS_VERSION_2 = 'memory-parameter-constraints/2'
_UNITS = ('effort_unit', 'speed_unit')


@dataclass(frozen=True)
class ParameterCheck:
    """One parameter of a candidate tuple against its constraint."""

    name: str
    baseline: float | str | None
    candidate: float | str | None
    constraint: str  # 'approved bound [lo, hi]', 'baseline retained', 'unit'
    ok: bool
    reason: str

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'name': self.name,
            'baseline': self.baseline,
            'candidate': self.candidate,
            'constraint': self.constraint,
            'ok': self.ok,
            'reason': self.reason,
        }


@dataclass(frozen=True)
class ConstraintResult:
    """The constraint checks on a candidate tuple."""

    candidate: ParameterTuple | None
    checks: tuple[ParameterCheck, ...]
    version: str = CONSTRAINTS_VERSION

    @property
    def violations(self) -> tuple[ParameterCheck, ...]:
        """Return the failed checks."""
        return tuple(c for c in self.checks if not c.ok)

    @property
    def parameters(self) -> ParameterTuple | None:
        """Return the candidate if every check passed (None: the baseline)."""
        return None if self.candidate is None or self.violations else self.candidate

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'version': self.version,
            'candidate': self.candidate.to_dict() if self.candidate else None,
            'checks': [c.to_dict() for c in self.checks],
            'accepted': self.parameters is not None,
        }


def constrain(
    candidate: ParameterTuple | None, baseline: Baseline, config: SelectionConfig
) -> ConstraintResult:
    """Return the checks of ``candidate`` against the validated limits."""
    version = CONSTRAINTS_VERSION_2 if config.bounds else CONSTRAINTS_VERSION
    if candidate is None:
        return ConstraintResult(None, (), version)
    base = baseline.parameters
    band = config.eligibility.get('initial_effort_band', 0.0)
    checks = []
    for unit in _UNITS:
        expected, actual = getattr(base, unit), getattr(candidate, unit)
        checks.append(
            ParameterCheck(
                unit,
                expected,
                actual,
                'unit',
                actual == expected,
                'native unit' if actual == expected else f'{actual} is not {expected}',
            )
        )
    for name in (f.name for f in fields(ParameterTuple) if f.name not in _UNITS):
        expected, actual = getattr(base, name), getattr(candidate, name)
        bound = config.bounds.get(name)
        if bound is not None and bound.enabled:
            checks.append(ranged(name, expected, actual, bound, baseline))
            continue
        if not config.bounds and name in config.bounded:
            checks.append(_bounded(name, expected, actual, band, baseline))
            continue
        retained = _same(expected, actual)
        if bound is not None:
            why = f'bound disabled ({bound.evidence}): the baseline value is retained'
        elif name in RECOMMENDABLE:
            why = 'no approved bound: the baseline value is retained'
        else:
            why = 'not recommendable: the baseline value is retained'

        checks.append(
            ParameterCheck(
                name,
                expected,
                actual,
                'baseline retained',
                retained,
                why if retained else f'{why}; the tuple differs ({actual!r} != {expected!r})',
            )
        )
    return ConstraintResult(candidate, tuple(checks), version)


def ranged(
    name: str,
    expected: float | None,
    actual: float | None,
    bound: EffortBounds,
    baseline: Baseline,
) -> ParameterCheck:
    """Check ``actual`` against an explicit schema 2 range for the baseline's gripper."""
    effort = baseline.parameters.effort_unit
    limits = bound.ranges.get(baseline.gripper)
    if limits is None:
        return ParameterCheck(
            name, expected, actual, 'explicit range', False, f'no range for {baseline.gripper}'
        )
    if limits.unit != effort:
        return ParameterCheck(
            name,
            expected,
            actual,
            'explicit range',
            False,
            f'the range is in {limits.unit}, the baseline in {effort}',
        )
    if actual is None:
        return ParameterCheck(name, expected, actual, 'explicit range', False, 'value unknown')
    low = max(limits.minimum, baseline.effort_min)
    high = min(limits.maximum, baseline.effort_max)
    tolerance = 1e-9 * max(1.0, abs(actual))
    ok = low - tolerance <= actual <= high + tolerance
    constraint = f'explicit range [{low:g}, {high:g}] {effort}'
    reason = 'within the explicit range' if ok else f'{actual:g} is outside [{low:g}, {high:g}]'
    return ParameterCheck(name, expected, actual, constraint, ok, reason)


def _bounded(
    name: str, expected: float | None, actual: float | None, band: float, baseline: Baseline
) -> ParameterCheck:
    if expected is None or actual is None:
        return ParameterCheck(name, expected, actual, 'approved bound', False, 'value unknown')
    low = max(expected - band * abs(expected), baseline.effort_min)
    high = min(expected + band * abs(expected), baseline.effort_max)
    tolerance = 1e-9 * max(1.0, abs(expected))
    ok = low - tolerance <= actual <= high + tolerance
    constraint = f'approved bound [{low:g}, {high:g}]'
    reason = 'within the approved bound' if ok else f'{actual:g} is outside [{low:g}, {high:g}]'
    return ParameterCheck(name, expected, actual, constraint, ok, reason)


def _same(expected: float | None, actual: float | None) -> bool:
    if expected is None or actual is None:
        return expected is actual
    return math.isclose(expected, actual, rel_tol=1e-9, abs_tol=1e-12)

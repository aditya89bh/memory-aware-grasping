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
Structured similarity of a past trial to the present one (05A C11).

``GraspQuery`` is the present trial as the application knows it *before
the grasp*: its hardware, its declared object and environment context
(``context``) and the decision time. In-trial measurements (the contact
aperture, a measured load) are refused in a query: they do not exist yet,
and the present trial's own measurements can never shape its initial
parameters.

``score`` compares the weighted attributes of the configuration
(``selection_config``, approved weights, provisional scales):

- numeric (grip width, mass, friction): ``max(0, 1 - |q - p| / scale)``,
  only in the same unit (another unit: incomparable, 0);
- categorical (shape, material, category): 1 if equal, else 0;
- expected load: its magnitude numerically, only when the declared
  directions are equal (different directions: 0); the duration is
  recorded but not compared.

An attribute unavailable on either side is **missing**: it scores 0 and
its weight stays in the denominator, so missing information never raises
the score; ``coverage`` is the share of the weight that was compared.
Every component keeps both values, its weight, its contribution and an
explanation. No embeddings, vector databases or language models.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from grasping_control.memory.context import (
    ContextModel,
    ContextValue,
    ENVIRONMENT_ATTRIBUTES,
    OBJECT_ATTRIBUTES,
    PRE_GRASP_ENVIRONMENT,
    PRE_GRASP_OBJECT,
)
from grasping_control.memory.experience import Experience, HardwareConfig
from grasping_control.memory.selection_config import AttributeSpec, SelectionConfig

SCORING_VERSION = 'structured-similarity/1'


class QueryError(ValueError):
    """A query holds information that is not available before the grasp."""


@dataclass(frozen=True)
class GraspQuery:
    """The present trial before its grasp: hardware, declared context, decision time."""

    hardware: HardwareConfig
    object_context: ContextModel
    environment_context: ContextModel
    decision_time: float  # wall clock (s since the epoch)
    trial_ref: str | None = None  # the present trial, excluded from its own history

    def __post_init__(self) -> None:
        """Refuse in-trial information and malformed contexts."""
        if self.object_context.names != OBJECT_ATTRIBUTES:
            raise QueryError('the query object context has the object attributes')
        if self.environment_context.names != ENVIRONMENT_ATTRIBUTES:
            raise QueryError('the query environment context has the environment attributes')
        for model, known in (
            (self.object_context, PRE_GRASP_OBJECT),
            (self.environment_context, PRE_GRASP_ENVIRONMENT),
        ):
            late = [n for n in model.available() if n not in known]
            if late:
                raise QueryError(f'{late} are measured during the grasp: not in a query')
        if not math.isfinite(self.decision_time):
            raise QueryError('the decision time must be finite')

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form (for the decision record)."""
        return {
            'hardware': self.hardware.to_dict(),
            'object_context': self.object_context.to_dict(),
            'environment_context': self.environment_context.to_dict(),
            'decision_time': self.decision_time,
            'trial_ref': self.trial_ref,
        }


@dataclass(frozen=True)
class ScoreComponent:
    """One weighted attribute's comparison."""

    attribute: str
    weight: float
    status: str  # compared, missing_in_query, missing_in_experience, missing_in_both
    similarity: float  # 0 when missing
    query: object
    experience: object
    explanation: str

    @property
    def contribution(self) -> float:
        """Return the weighted similarity."""
        return self.weight * self.similarity

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'attribute': self.attribute,
            'weight': self.weight,
            'status': self.status,
            'similarity': self.similarity,
            'contribution': self.contribution,
            'query': self.query,
            'experience': self.experience,
            'explanation': self.explanation,
        }


@dataclass(frozen=True)
class Score:
    """A similarity score, its coverage and its components."""

    score: float  # sum of contributions / sum of all weights
    coverage: float  # compared weight / sum of all weights
    components: tuple[ScoreComponent, ...]
    version: str = SCORING_VERSION

    @property
    def missing(self) -> tuple[str, ...]:
        """Return the attributes that could not be compared."""
        return tuple(c.attribute for c in self.components if c.status != 'compared')

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'version': self.version,
            'score': self.score,
            'coverage': self.coverage,
            'missing': list(self.missing),
            'components': [c.to_dict() for c in self.components],
        }


def score(query: GraspQuery, experience: Experience, config: SelectionConfig) -> Score:
    """Return the structured similarity of ``experience`` to ``query``."""
    components = tuple(_component(spec, query, experience) for spec in config.attributes)
    total = sum(c.weight for c in components)
    compared = sum(c.weight for c in components if c.status == 'compared')
    return Score(sum(c.contribution for c in components) / total, compared / total, components)


def _values(spec: AttributeSpec, model: ContextModel) -> dict[str, ContextValue]:
    names: tuple[str, ...] = (spec.name,)
    if spec.kind == 'expected_load':
        names = ('expected_load_n', 'expected_load_direction', 'expected_load_duration_s')
    return {n: model.get(n) for n in names}


def _shown(values: dict[str, ContextValue]) -> object:
    shown = {n: (v.value, v.unit, v.source.value) for n, v in values.items() if v.available}
    return shown or None


def _component(spec: AttributeSpec, query: GraspQuery, experience: Experience) -> ScoreComponent:
    context = 'object_context' if spec.context == 'object' else 'environment_context'
    mine = _values(spec, getattr(query, context))
    past = _values(spec, getattr(experience, context))
    needed = (
        ('expected_load_n', 'expected_load_direction')
        if spec.kind == 'expected_load'
        else (spec.name,)
    )
    have_mine = all(mine[n].available for n in needed)
    have_past = all(past[n].available for n in needed)

    def made(status: str, value: float, explanation: str) -> ScoreComponent:
        return ScoreComponent(
            spec.name, spec.weight, status, value, _shown(mine), _shown(past), explanation
        )

    if not (have_mine and have_past):
        status = (
            'missing_in_both'
            if not (have_mine or have_past)
            else 'missing_in_query'
            if not have_mine
            else 'missing_in_experience'
        )
        return made(status, 0.0, f'{spec.name} unavailable ({status}); scores 0, weight kept')
    if spec.kind == 'categorical':
        a, b = mine[spec.name].value, past[spec.name].value
        return made('compared', float(a == b), f'{spec.name} {a!r} vs {b!r}')
    if spec.kind == 'expected_load':
        a, b = mine['expected_load_direction'].value, past['expected_load_direction'].value
        if a != b:
            return made('compared', 0.0, f'expected load directions differ ({a!r} vs {b!r})')
        return made('compared', *_numeric(spec, mine['expected_load_n'], past['expected_load_n']))
    return made('compared', *_numeric(spec, mine[spec.name], past[spec.name]))


def _numeric(spec: AttributeSpec, a: ContextValue, b: ContextValue) -> tuple[float, str]:
    """Return the numeric similarity of ``a`` and ``b`` and its explanation."""
    assert spec.scale is not None
    if a.unit != spec.unit or b.unit != spec.unit:
        return 0.0, f'{spec.name} units {a.unit!r}/{b.unit!r} are not {spec.unit!r}'
    difference = abs(float(str(a.value)) - float(str(b.value)))
    value = max(0.0, 1.0 - difference / spec.scale)
    return value, (
        f'{spec.name} differs by {difference:.6g} {spec.unit} (scale {spec.scale:g}): {value:.3f}'
    )

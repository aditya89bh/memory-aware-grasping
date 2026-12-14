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
Explainable structured similarity, ranking and compatibility (C34-C36).

**Similarity (C34).** A query describes the present task as the
application knows it (hardware, object and environment context, with the
same sources as an experience). Each weighted attribute gives a component:

- category (declared, exact): 1 if equal, 0 otherwise;
- numeric attributes (width, contact aperture, mass, friction):
  ``max(0, 1 - |a - b| / scale)``;
- shape and environment attributes (exact): 1 or 0.

An attribute unavailable on either side is **missing**: its component is
0 and its weight still counts in the denominator, so a missing attribute
never increases similarity. ``coverage`` is the share of the weight that
could be compared. No embeddings, vector databases or language models:
every number is traceable to two values and a scale.

**Ranking (C35).** ``rank`` returns the top-k compatible experiences by
score (ties by recency, then id), each with its components, missing
attributes, compatibility, reliability and reasons. The weights and
scales (``SimilarityWeights``) are provisional: they are not tuned, and
the version is recorded with every result.

**Compatibility and reliability (C36).** Before scoring, an experience is
rejected (with reasons, and listed) when its gripper or backend differs
(no cross-gripper transfer), its effort or speed semantics differ, its
hardware configuration is not supported, its schema is incompatible, its
observations were invalid or its outcome rests on no usable evidence.
Outcome labels are reported as stored (success, failure and unknown stay
distinct) and play no part in the score.

Retrieval returns past experiences and explanations only: it recommends
no parameter and no controller reads it.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field

from grasping_control.memory.context import (
    ContextModel,
    ContextValue,
    environment_context,
    object_context,
)
from grasping_control.memory.evidence import Reliability
from grasping_control.memory.experience import Experience, HardwareConfig, SCHEMA_VERSION

# /0.1: grasp-experience/2 has no 'external_load'; its declared expected load
# direction takes that attribute's place and weight (05A C03).
WEIGHTS_VERSION = 'structured-similarity/0.1'

# (context, attribute, kind): kind 'exact' or 'numeric'
ATTRIBUTES = (
    ('object', 'category', 'exact'),
    ('object', 'width_m', 'numeric'),
    ('object', 'contact_aperture_m', 'numeric'),
    ('object', 'mass_kg', 'numeric'),
    ('object', 'friction', 'numeric'),
    ('object', 'shape', 'exact'),
    ('environment', 'support', 'exact'),
    ('environment', 'expected_load_direction', 'exact'),
    ('environment', 'execution', 'exact'),
)


@dataclass(frozen=True)
class SimilarityWeights:
    """Provisional weights and numeric scales (not tuned)."""

    weights: Mapping[str, float] = field(
        default_factory=lambda: {
            'category': 1.0,
            'width_m': 1.0,
            'contact_aperture_m': 1.0,
            'mass_kg': 0.5,
            'friction': 0.5,
            'shape': 0.5,
            'support': 0.25,
            'expected_load_direction': 0.25,
            'execution': 0.5,
        }
    )
    scales: Mapping[str, float] = field(
        default_factory=lambda: {
            'width_m': 0.02,
            'contact_aperture_m': 0.02,
            'mass_kg': 0.2,
            'friction': 0.5,
        }
    )
    version: str = WEIGHTS_VERSION
    status: str = 'provisional'

    def __post_init__(self) -> None:
        """Require known attributes, non-negative weights and positive scales."""
        names = {name for _, name, _ in ATTRIBUTES}
        if set(self.weights) - names:
            raise ValueError(f'unknown weighted attributes {sorted(set(self.weights) - names)}')
        if any(w < 0 for w in self.weights.values()) or sum(self.weights.values()) <= 0:
            raise ValueError('weights are non-negative with a positive sum')
        numeric = {name for _, name, kind in ATTRIBUTES if kind == 'numeric'}
        for name in numeric & set(self.weights):
            if self.scales.get(name, 0.0) <= 0:
                raise ValueError(f'numeric attribute {name!r} needs a positive scale')

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'version': self.version,
            'status': self.status,
            'weights': dict(self.weights),
            'scales': dict(self.scales),
        }


@dataclass(frozen=True)
class Query:
    """The present task as the application knows it."""

    hardware: HardwareConfig
    object_context: ContextModel = field(default_factory=object_context)
    environment_context: ContextModel = field(default_factory=environment_context)


@dataclass(frozen=True)
class Component:
    """One attribute's contribution to a similarity score."""

    attribute: str
    weight: float
    status: str  # compared, missing_in_query, missing_in_experience, missing_in_both
    similarity: float  # 0 when missing
    query: dict[str, object]
    experience: dict[str, object]
    explanation: str

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'attribute': self.attribute,
            'weight': self.weight,
            'status': self.status,
            'similarity': self.similarity,
            'contribution': self.weight * self.similarity,
            'query': self.query,
            'experience': self.experience,
            'explanation': self.explanation,
        }


@dataclass(frozen=True)
class Similarity:
    """A score with its components."""

    score: float  # weighted mean over every weighted attribute, missing as 0
    coverage: float  # share of the weight that could be compared
    components: tuple[Component, ...]

    @property
    def missing(self) -> tuple[str, ...]:
        """Return the attributes that could not be compared."""
        return tuple(c.attribute for c in self.components if c.status != 'compared')


def _compare(
    name: str, kind: str, query: ContextValue, past: ContextValue, weights: SimilarityWeights
) -> Component:
    weight = float(weights.weights.get(name, 0.0))
    sides = (query.to_dict(), past.to_dict())
    if not query.available or not past.available:
        status = (
            'missing_in_both'
            if not query.available and not past.available
            else 'missing_in_query'
            if not query.available
            else 'missing_in_experience'
        )
        return Component(name, weight, status, 0.0, *sides, f'{name} unavailable; counts as 0')
    if kind == 'exact':
        same = query.value == past.value
        return Component(
            name,
            weight,
            'compared',
            1.0 if same else 0.0,
            *sides,
            f'{name} {"equal" if same else "different"} ({query.value!r} / {past.value!r})',
        )
    if (
        isinstance(query.value, bool)
        or isinstance(past.value, bool)
        or not (isinstance(query.value, (int, float)) and isinstance(past.value, (int, float)))
    ):
        return Component(
            name, weight, 'compared', 0.0, *sides, f'{name} not numeric on both sides'
        )
    if query.unit != past.unit:
        return Component(name, weight, 'compared', 0.0, *sides, f'{name} units differ')
    scale = float(weights.scales[name])
    difference = abs(float(query.value) - float(past.value))
    value = max(0.0, 1.0 - difference / scale)
    return Component(
        name,
        weight,
        'compared',
        value,
        *sides,
        f'{name} differs by {difference:.6g} {query.unit} (scale {scale:g}): {value:.3f}',
    )


def similarity(
    query: Query, experience: Experience, weights: SimilarityWeights | None = None
) -> Similarity:
    """Return the structured similarity of ``experience`` to ``query``."""
    weights = weights or SimilarityWeights()
    components = []
    for context, name, kind in ATTRIBUTES:
        if name not in weights.weights:
            continue
        if context == 'object':
            pair = (query.object_context.get(name), experience.object_context.get(name))
        else:
            pair = (
                query.environment_context.get(name),
                experience.environment_context.get(name),
            )
        components.append(_compare(name, kind, *pair, weights))
    total = sum(c.weight for c in components)
    score = sum(c.weight * c.similarity for c in components) / total
    compared = sum(c.weight for c in components if c.status == 'compared')
    return Similarity(score, compared / total, tuple(components))


@dataclass(frozen=True)
class Compatibility:
    """Whether an experience may be compared with the query, and why not."""

    compatible: bool
    reasons: tuple[str, ...]


def compatibility(
    query: Query,
    experience: Experience,
    supported_hardware: Iterable[str] | None = None,
) -> Compatibility:
    """
    Return whether ``experience`` is compatible with ``query`` (C36).

    ``supported_hardware``: hardware configuration ids this deployment
    supports (None: only the query's own).
    """
    reasons = []
    hardware, past = query.hardware, experience.hardware
    if past.gripper_id != hardware.gripper_id:
        reasons.append(
            f'gripper {past.gripper_id} is not {hardware.gripper_id} (no cross-gripper transfer)'
        )
    if past.backend_id != hardware.backend_id:
        reasons.append(f'backend {past.backend_id} is not {hardware.backend_id}')
    if (past.effort_quantity, past.effort_unit) != (
        hardware.effort_quantity,
        hardware.effort_unit,
    ):
        reasons.append(
            f'effort semantics {past.effort_quantity} [{past.effort_unit}] are not '
            f'{hardware.effort_quantity} [{hardware.effort_unit}]'
        )
    if (past.speed_quantity, past.speed_unit) != (hardware.speed_quantity, hardware.speed_unit):
        reasons.append(
            f'speed semantics {past.speed_quantity} [{past.speed_unit}] are not '
            f'{hardware.speed_quantity} [{hardware.speed_unit}]'
        )
    supported = set(supported_hardware or (hardware.config_id,))
    if past.config_id not in supported:
        reasons.append(f'hardware configuration {past.config_id} is not supported')
    if experience.schema_version != SCHEMA_VERSION:
        reasons.append(f'schema {experience.schema_version} is not {SCHEMA_VERSION}')
    if not experience.measurement_validity.valid:
        reasons.append("the experience's observations were invalid")
    if experience.outcome.reliability is Reliability.NONE:
        reasons.append('the outcome rests on no usable evidence')
    return Compatibility(not reasons, tuple(reasons))


@dataclass(frozen=True)
class RetrievedExperience:
    """One ranked experience with its explanation."""

    rank: int
    experience: Experience
    similarity: Similarity
    compatibility: Compatibility
    reasons: tuple[str, ...]

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible explanation (no recommendation)."""
        experience = self.experience
        return {
            'rank': self.rank,
            'experience_id': experience.experience_id,
            'trial_ref': experience.trial_ref,
            'score': self.similarity.score,
            'coverage': self.similarity.coverage,
            'components': [c.to_dict() for c in self.similarity.components],
            'missing': list(self.similarity.missing),
            'compatibility': {
                'compatible': self.compatibility.compatible,
                'reasons': list(self.compatibility.reasons),
            },
            'reliability': {
                'outcome_label': experience.outcome.label.value,
                'reliability': experience.outcome.reliability.value,
                'evidence_types': list(experience.outcome.evidence_types),
                'indications': list(experience.outcome.indications),
                'observations_valid': experience.measurement_validity.valid,
            },
            'reasons': list(self.reasons),
        }


@dataclass(frozen=True)
class Retrieval:
    """The result of one retrieval: ranked and rejected experiences."""

    ranked: tuple[RetrievedExperience, ...]
    rejected: tuple[tuple[str, tuple[str, ...]], ...]  # (experience id, reasons)
    weights: SimilarityWeights
    k: int

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'weights': self.weights.to_dict(),
            'k': self.k,
            'ranked': [r.to_dict() for r in self.ranked],
            'rejected': [{'experience_id': i, 'reasons': list(r)} for i, r in self.rejected],
            'note': 'past experiences and explanations only; no recommendation',
        }


def rank(
    query: Query,
    experiences: Sequence[Experience],
    k: int,
    weights: SimilarityWeights | None = None,
    supported_hardware: Iterable[str] | None = None,
) -> Retrieval:
    """Return the top-``k`` compatible experiences for ``query``, explained (C35)."""
    if k <= 0:
        raise ValueError('k must be positive')
    weights = weights or SimilarityWeights()
    supported = None if supported_hardware is None else tuple(supported_hardware)
    scored = []
    rejected = []
    for experience in experiences:
        check = compatibility(query, experience, supported)
        if not check.compatible:
            rejected.append((experience.experience_id, check.reasons))
            continue
        scored.append((similarity(query, experience, weights), check, experience))
    scored.sort(key=lambda item: (-item[0].score, -item[2].recorded_at, item[2].experience_id))
    ranked = []
    for position, (score, check, experience) in enumerate(scored[:k], start=1):
        reasons = [c.explanation for c in score.components if c.weight > 0]
        reasons.append(
            f'outcome {experience.outcome.label.value} ({experience.outcome.reliability.value} '
            'evidence); not used in the score'
        )
        ranked.append(RetrievedExperience(position, experience, score, check, tuple(reasons)))
    return Retrieval(tuple(ranked), tuple(rejected), weights, k)

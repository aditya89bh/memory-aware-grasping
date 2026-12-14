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
Similarity-weighted medoid selection of an observed parameter tuple (05A C15).

When the eligibility gates make memory active (C14), one parameter tuple
is chosen among the *supporting* trials, the confirmed successful trials
that passed every gate. The choice is always a tuple some past trial
actually ran: parameters are never averaged or mixed into a combination
no trial tested.

Distance (``config/memory_selection.yaml``, ``selection``): for two
tuples ``a`` and ``b``,

    d(a, b) = mean over p in RECOMMENDABLE of |a_p - b_p| / (scale_p * |base_p|)

where ``base_p`` is the frozen adaptive baseline's value and ``scale_p``
the configured provisional share (0.20, the approved initial effort
band). Each difference is thus counted in shares of the baseline's own
value, so apertures in metres, speeds in m/s or rad/s and efforts in N
or N·m are comparable without conversion. Tuples must be in the
baseline's native units.

Cost: ``cost(c) = sum_j s_j * d(c, j)`` over every candidate ``j``
(``c`` itself included, at distance 0), ``s_j`` the similarity of trial
``j`` to the query. The selected tuple has the lowest cost: the observed
tuple closest to what the most similar successful trials ran.

Ties (costs within 1e-9) go to the higher own similarity, then the more
recently finished trial, then the smaller experience id, so the choice
is deterministic and independent of the input order.

A supporting trial missing a recommendable value is not a candidate
(its tuple could not be executed as observed). If fewer complete
candidates than the eligibility's minimum remain, or a baseline value
cannot normalise a distance, the decision falls back to the baseline.
This step only selects; the parameter constraints (C17) and negative
evidence (C16) are checked afterwards.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from grasping_control.memory.eligibility import Eligibility, EligibilityEntry
from grasping_control.memory.history import finished_by
from grasping_control.memory.parameters import ParameterTuple, RECOMMENDABLE
from grasping_control.memory.selection_config import SelectionConfig

SELECTION_VERSION = 'memory-medoid/1'
TIE_TOLERANCE = 1e-9


@dataclass(frozen=True)
class MedoidCandidate:
    """One supporting trial's tuple and its similarity-weighted cost."""

    entry: EligibilityEntry
    cost: float
    distances: dict[str, float]  # experience id -> normalised distance

    @property
    def experience_id(self) -> str:
        """Return the candidate's experience id."""
        return self.entry.ranked.experience_id

    @property
    def similarity(self) -> float:
        """Return the candidate's similarity to the query."""
        return self.entry.ranked.score.score

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'experience_id': self.experience_id,
            'trial_ref': self.entry.ranked.trial.experience.trial_ref,
            'similarity': self.similarity,
            'cost': self.cost,
            'distances': dict(self.distances),
            'parameters': self.entry.parameters.to_dict(),
        }


@dataclass(frozen=True)
class MedoidSelection:
    """The selected observed tuple, or why there is none."""

    eligibility: Eligibility
    candidates: tuple[MedoidCandidate, ...]  # in selection order, the chosen first
    excluded: tuple[tuple[str, str], ...]  # (experience id, reason)
    chosen: MedoidCandidate | None
    method: str
    scales: dict[str, float]
    reasons: tuple[str, ...]
    version: str = SELECTION_VERSION

    @property
    def parameters(self) -> ParameterTuple | None:
        """Return the selected observed tuple (None: fall back to the baseline)."""
        return self.chosen.entry.parameters if self.chosen else None

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'version': self.version,
            'method': self.method,
            'scales': dict(self.scales),
            'chosen': self.chosen.experience_id if self.chosen else None,
            'parameters': self.parameters.to_dict() if self.parameters else None,
            'candidates': [c.to_dict() for c in self.candidates],
            'excluded': [{'experience_id': i, 'reason': r} for i, r in self.excluded],
            'reasons': list(self.reasons),
        }


def select_medoid(eligibility: Eligibility, config: SelectionConfig) -> MedoidSelection:
    """Return the similarity-weighted medoid of the supporting trials' tuples."""
    scales = dict(config.distance_scales)

    def result(
        candidates: tuple[MedoidCandidate, ...],
        excluded: list[tuple[str, str]],
        chosen: MedoidCandidate | None,
        reason: str,
    ) -> MedoidSelection:
        return MedoidSelection(
            eligibility, candidates, tuple(excluded), chosen, config.method, scales, (reason,)
        )

    if not eligibility.active:
        return result((), [], None, 'memory inactive: ' + '; '.join(eligibility.reasons))
    base = eligibility.baseline.parameters
    try:
        norms = normalisers(base, scales)
    except ValueError as error:
        return result((), [], None, str(error))
    complete: list[EligibilityEntry] = []
    excluded: list[tuple[str, str]] = []
    for entry in eligibility.supporting:
        reason = incomplete(entry.parameters, base)
        if reason:
            excluded.append((entry.ranked.experience_id, reason))
        else:
            complete.append(entry)
    needed = int(eligibility.gates['min_confirmed_successes'])
    if len(complete) < needed:
        return result(
            (),
            excluded,
            None,
            f'{len(complete)} complete supporting tuple(s); {needed} needed',
        )
    candidates = []
    for c in complete:
        distances = {
            j.ranked.experience_id: tuple_distance(c.parameters, j.parameters, norms)
            for j in complete
        }
        cost = sum(j.ranked.score.score * distances[j.ranked.experience_id] for j in complete)
        candidates.append(MedoidCandidate(c, cost, distances))
    ordered = _ordered(candidates)
    chosen = ordered[0]
    return result(
        tuple(ordered),
        excluded,
        chosen,
        f'observed tuple of {chosen.experience_id} has the lowest similarity-weighted '
        f'cost {chosen.cost:.6g} among {len(ordered)} supporting tuple(s)',
    )


def _ordered(candidates: list[MedoidCandidate]) -> list[MedoidCandidate]:
    # Deterministic: costs within the tolerance tie and are broken by the
    # documented keys, whatever order the candidates came in.
    by_id = sorted(candidates, key=lambda c: c.experience_id)
    by_recency = sorted(by_id, key=lambda c: -finished_by(c.entry.ranked.trial.experience))
    by_similarity = sorted(by_recency, key=lambda c: -c.similarity)
    ordered: list[MedoidCandidate] = []
    remaining = by_similarity
    while remaining:
        lowest = min(c.cost for c in remaining)
        tied = [c for c in remaining if c.cost <= lowest + TIE_TOLERANCE]
        ordered.extend(tied)
        remaining = [c for c in remaining if c not in tied]
    return ordered


def normalisers(base: ParameterTuple, scales: dict[str, float]) -> dict[str, float]:
    """Return each recommendable parameter's distance unit (scale x |baseline|)."""
    norms = {}
    for name in RECOMMENDABLE:
        value = getattr(base, name)
        if value is None or value == 0 or not math.isfinite(value):
            raise ValueError(f'baseline {name} {value!r} cannot normalise a distance')
        norms[name] = scales[name] * abs(value)
    return norms


def incomplete(parameters: ParameterTuple, base: ParameterTuple) -> str:
    """Return why ``parameters`` cannot be compared with ``base`` ('' if it can)."""
    if parameters.effort_unit != base.effort_unit or parameters.speed_unit != base.speed_unit:
        return (
            f'units {parameters.effort_unit}/{parameters.speed_unit} are not the '
            f'baseline {base.effort_unit}/{base.speed_unit}'
        )
    missing = [n for n in RECOMMENDABLE if getattr(parameters, n) is None]
    if missing:
        return f'missing recommendable value(s) {missing}: not executable as observed'
    return ''


def tuple_distance(a: ParameterTuple, b: ParameterTuple, norms: dict[str, float]) -> float:
    """Return the normalised distance between two complete tuples."""
    total = 0.0
    for name, norm in norms.items():
        x, y = getattr(a, name), getattr(b, name)
        assert x is not None and y is not None  # complete tuples only
        total += abs(x - y) / norm
    return total / len(norms)

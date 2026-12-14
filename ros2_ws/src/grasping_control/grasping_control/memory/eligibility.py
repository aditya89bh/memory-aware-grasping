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
Eligibility gates on retrieved experiences (05A C14).

A retrieved experience (``retrieval``) can *support* a memory
recommendation only if it passes every gate (``config/memory_selection.yaml``,
``eligibility``; approved values):

- similarity at least 75 % and coverage at least 70 %;
- its outcome is a *confirmed success* (``outcome``: direct evidence;
  indirect, unresolved, ambiguous or absent evidence never supports);
- its observations were valid;
- its hardware is compatible (``compatibility``);
- its initial effort was within ±20 % of the frozen adaptive baseline's
  initial effort, and within the baseline's effort range, in the same
  native unit;
- it is not a duplicate: one trial counts once, however many records or
  confirmations it has.

Memory is *active* only with at least three such supporting trials among
the retrieved top five; otherwise the decision falls back to the frozen
adaptive baseline. Confirmed failures that pass the similarity, coverage,
validity and compatibility gates are kept as *negative evidence* (C16).

These gates decide whether past evidence is sufficient to act on. They
are not safety guarantees: the adaptive controller's own limits, budgets,
deadlines and recovery apply unchanged to every trial.
"""

from __future__ import annotations

from dataclasses import dataclass

from grasping_control.memory.outcome import EvidenceClass
from grasping_control.memory.parameters import Baseline, ParameterTuple
from grasping_control.memory.retrieval import RankedExperience, RetrievalResult
from grasping_control.memory.selection_config import SelectionConfig

ELIGIBILITY_VERSION = 'memory-eligibility/1'
SUPPORTING, NEGATIVE, REJECTED = 'supporting', 'negative', 'rejected'


@dataclass(frozen=True)
class EligibilityEntry:
    """One retrieved experience's role and the gates' reasons."""

    ranked: RankedExperience
    parameters: ParameterTuple
    role: str  # supporting, negative or rejected
    reasons: tuple[str, ...]
    # Passed the similarity, coverage, validity, compatibility and duplicate
    # gates: comparable to the query whatever its outcome (C16 reads this).
    comparable: bool = True

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'experience_id': self.ranked.experience_id,
            'trial_ref': self.ranked.trial.experience.trial_ref,
            'rank': self.ranked.rank,
            'role': self.role,
            'reasons': list(self.reasons),
            'comparable': self.comparable,
            'parameters': self.parameters.to_dict(),
        }


@dataclass(frozen=True)
class Eligibility:
    """The gates' verdict on a retrieval."""

    entries: tuple[EligibilityEntry, ...]
    baseline: Baseline
    gates: dict[str, float]
    reasons: tuple[str, ...]  # why memory is or is not active
    version: str = ELIGIBILITY_VERSION

    @property
    def supporting(self) -> tuple[EligibilityEntry, ...]:
        """Return the confirmed successful trials that passed every gate."""
        return tuple(e for e in self.entries if e.role == SUPPORTING)

    @property
    def negative(self) -> tuple[EligibilityEntry, ...]:
        """Return the comparable confirmed failures (cautionary evidence)."""
        return tuple(e for e in self.entries if e.role == NEGATIVE)

    @property
    def active(self) -> bool:
        """Return whether enough independent confirmed successes support memory."""
        return len(self.supporting) >= self.gates['min_confirmed_successes']

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'version': self.version,
            'active': self.active,
            'gates': dict(self.gates),
            'baseline': self.baseline.to_dict(),
            'supporting': len(self.supporting),
            'negative': len(self.negative),
            'entries': [e.to_dict() for e in self.entries],
            'reasons': list(self.reasons),
            'note': 'eligibility gates are not safety guarantees',
        }


def assess_eligibility(
    retrieval: RetrievalResult, baseline: Baseline, config: SelectionConfig
) -> Eligibility:
    """Return which retrieved experiences support, caution against or are rejected."""
    gates = config.eligibility
    entries = []
    seen_trials: set[str] = set()
    seen_sources: set[str] = set()
    for ranked in retrieval.retrieved:
        experience = ranked.trial.experience
        parameters = ParameterTuple.of(experience)
        comparable: list[str] = []  # reasons it is not comparable at all
        if ranked.score.score < gates['min_similarity']:
            comparable.append(
                f'similarity {ranked.score.score:.3f} below {gates["min_similarity"]:.2f}'
            )
        if ranked.score.coverage < gates['min_coverage']:
            comparable.append(
                f'coverage {ranked.score.coverage:.3f} below {gates["min_coverage"]:.2f}'
            )
        if not experience.measurement_validity.valid:
            comparable.append('invalid observations')
        if not ranked.compatibility.compatible:
            comparable.append('incompatible hardware')
        source = experience.provenance['source_sha256']
        if experience.trial_ref in seen_trials or source in seen_sources:
            comparable.append('duplicate of a trial already counted')
        seen_trials.add(experience.trial_ref)
        seen_sources.add(source)
        evidence = ranked.trial.resolution.evidence_class
        if comparable:
            entries.append(
                EligibilityEntry(ranked, parameters, REJECTED, tuple(comparable), False)
            )
            continue
        if evidence is EvidenceClass.CONFIRMED_FAILURE:
            entries.append(
                EligibilityEntry(
                    ranked,
                    parameters,
                    NEGATIVE,
                    ('comparable confirmed failure: cautionary evidence (cause not assumed)',),
                )
            )
            continue
        reasons = []
        if evidence is not EvidenceClass.CONFIRMED_SUCCESS:
            reasons.append(_evidence_reason(evidence))
        reasons.extend(_effort_reasons(parameters, baseline, gates['initial_effort_band']))
        if reasons:
            entries.append(EligibilityEntry(ranked, parameters, REJECTED, tuple(reasons)))
        else:
            entries.append(
                EligibilityEntry(
                    ranked, parameters, SUPPORTING, ('confirmed success; every gate passed',)
                )
            )
    supporting = sum(1 for e in entries if e.role == SUPPORTING)
    needed = int(gates['min_confirmed_successes'])
    summary = (
        f'{supporting} independent confirmed successful trial(s) passed every gate; '
        f'{needed} needed among the top {config.k}'
    )
    return Eligibility(tuple(entries), baseline, dict(gates), (summary,))


def _evidence_reason(evidence: EvidenceClass) -> str:
    return {
        EvidenceClass.UNRESOLVED_CONFLICT: 'unresolved conflicting evidence',
        EvidenceClass.INDIRECT_POSITIVE: 'indirect evidence only (advisory)',
        EvidenceClass.INDIRECT_NEGATIVE: 'indirect evidence only (advisory)',
        EvidenceClass.NONE: 'no confirmed outcome (unknown)',
    }[evidence]


def _effort_reasons(parameters: ParameterTuple, baseline: Baseline, band: float) -> list[str]:
    effort, base = parameters.initial_effort, baseline.parameters.initial_effort
    if parameters.effort_unit != baseline.parameters.effort_unit:
        return [f'effort unit {parameters.effort_unit} is not {baseline.parameters.effort_unit}']
    if effort is None or base is None:
        return ['initial effort unknown']
    reasons = []
    if abs(effort - base) > band * abs(base) + 1e-12:
        reasons.append(
            f'initial effort {effort:g} is outside ±{band:.0%} of the baseline {base:g}'
        )
    if not baseline.effort_min <= effort <= baseline.effort_max:
        reasons.append(
            f'initial effort {effort:g} is outside the effort range '
            f'[{baseline.effort_min:g}, {baseline.effort_max:g}]'
        )
    return reasons

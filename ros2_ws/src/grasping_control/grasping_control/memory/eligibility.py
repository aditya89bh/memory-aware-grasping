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

Under the separately versioned policy ``memory-eligibility/2+sim-supervised``
(``eligibility_policy``, 05F C11; ADR 0006), and only when a decision names
it, a comparable trial **without** confirmed evidence counts by its valid
offline supervisory label: a simulation-supervised success may support, a
simulation-supervised failure is negative evidence. Every gate, k and the
minimum number of supporting trials are unchanged; confirmed evidence takes
precedence, and indirect or conflicting confirmation evidence keeps its
reason.

Under ``memory-eligibility/3+evidence-quality`` (06B C02), additionally,
a success may support only if the policy's evidence-quality index
qualifies it: its own label is valid and its five-effort sweep is
complete (``evidence_quality``). A success from an incomplete sweep, or
one absent from the index, is rejected and kept for audit with its
reason. Invalid evaluations and missing trials never count as success or
failure; valid failures stay comparable negative evidence.

These gates decide whether past evidence is sufficient to act on. They
are not safety guarantees: the adaptive controller's own limits, budgets,
deadlines and recovery apply unchanged to every trial.
"""

from __future__ import annotations

from dataclasses import dataclass

from grasping_control.memory.constraints import ranged
from grasping_control.memory.eligibility_policy import EligibilityPolicy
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
    # Set only when a simulation-supervised label stood for the outcome.
    supervised: EvidenceClass | None = None

    @property
    def evidence(self) -> EvidenceClass:
        """Return the evidence the entry was judged on."""
        return self.supervised or self.ranked.trial.resolution.evidence_class

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        record: dict[str, object] = {
            'experience_id': self.ranked.experience_id,
            'trial_ref': self.ranked.trial.experience.trial_ref,
            'rank': self.ranked.rank,
            'role': self.role,
            'reasons': list(self.reasons),
            'comparable': self.comparable,
            'parameters': self.parameters.to_dict(),
        }
        if self.supervised is not None:
            label = self.ranked.trial.supervision
            record['evidence'] = self.supervised.value
            record['supervisory_label_id'] = None if label is None else label.label_id
        return record


@dataclass(frozen=True)
class Eligibility:
    """The gates' verdict on a retrieval."""

    entries: tuple[EligibilityEntry, ...]
    baseline: Baseline
    gates: dict[str, float]
    reasons: tuple[str, ...]  # why memory is or is not active
    version: str = ELIGIBILITY_VERSION
    policy: dict[str, str] | None = None  # the policy file's identity, if any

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
            **({'policy': dict(self.policy)} if self.policy is not None else {}),
        }


def assess_eligibility(
    retrieval: RetrievalResult,
    baseline: Baseline,
    config: SelectionConfig,
    policy: EligibilityPolicy | None = None,
) -> Eligibility:
    """Return which retrieved experiences support, caution against or are rejected."""
    if policy is not None:
        policy.check(config)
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
        supervised = None
        if (
            policy is not None
            and evidence is EvidenceClass.NONE
            and policy.accepts(ranked.trial.supervision)
        ):
            label = ranked.trial.supervision
            assert label is not None and label.supervisory_outcome is not None
            supervised = (
                EvidenceClass.SUPERVISED_SUCCESS
                if label.supervisory_outcome.value == 'success'
                else EvidenceClass.SUPERVISED_FAILURE
            )
            evidence = supervised
        if comparable:
            entries.append(
                EligibilityEntry(ranked, parameters, REJECTED, tuple(comparable), False)
            )
            continue
        if evidence in (EvidenceClass.CONFIRMED_FAILURE, EvidenceClass.SUPERVISED_FAILURE):
            kind = 'confirmed' if supervised is None else 'simulation-supervised'
            entries.append(
                EligibilityEntry(
                    ranked,
                    parameters,
                    NEGATIVE,
                    (f'comparable {kind} failure: cautionary evidence (cause not assumed)',),
                    supervised=supervised,
                )
            )
            continue
        reasons = []
        if evidence not in (EvidenceClass.CONFIRMED_SUCCESS, EvidenceClass.SUPERVISED_SUCCESS):
            reasons.append(_evidence_reason(evidence, policy, ranked))
        elif policy is not None and policy.quality is not None:
            qualification = policy.quality.qualify(ranked.experience_id)
            if not qualification.qualified:
                reasons.append(qualification.reason)
        if config.bounds:
            reasons.extend(_bound_reasons(parameters, baseline, config))
        else:
            reasons.extend(_effort_reasons(parameters, baseline, gates['initial_effort_band']))
        if reasons:
            entries.append(
                EligibilityEntry(
                    ranked, parameters, REJECTED, tuple(reasons), supervised=supervised
                )
            )
        else:
            kind = 'confirmed' if supervised is None else 'simulation-supervised'
            entries.append(
                EligibilityEntry(
                    ranked,
                    parameters,
                    SUPPORTING,
                    (f'{kind} success; every gate passed',),
                    supervised=supervised,
                )
            )
    supporting = sum(1 for e in entries if e.role == SUPPORTING)
    needed = int(gates['min_confirmed_successes'])
    if policy is None:
        summary = (
            f'{supporting} independent confirmed successful trial(s) passed every gate; '
            f'{needed} needed among the top {config.k}'
        )
        return Eligibility(tuple(entries), baseline, dict(gates), (summary,))
    qualified = '' if policy.quality is None else f', {policy.quality.rule}'
    summary = (
        f'{supporting} independent successful trial(s) (confirmed or simulation-supervised'
        f'{qualified}) passed every gate; {needed} needed among the top {config.k}'
    )
    return Eligibility(
        tuple(entries), baseline, dict(gates), (summary,), policy.version, policy.identity()
    )


def _evidence_reason(
    evidence: EvidenceClass, policy: EligibilityPolicy | None, ranked: RankedExperience
) -> str:
    if policy is not None and evidence is EvidenceClass.NONE:
        label = ranked.trial.supervision
        if label is None:
            return 'no confirmed outcome and no supervisory label as of the decision (unknown)'
        if not label.usable:
            return f'invalid evaluation: {label.invalid_reason} (never eligible)'
        return 'supervisory label not accepted by the policy'
    return {
        EvidenceClass.UNRESOLVED_CONFLICT: 'unresolved conflicting evidence',
        EvidenceClass.INDIRECT_POSITIVE: 'indirect evidence only (advisory)',
        EvidenceClass.INDIRECT_NEGATIVE: 'indirect evidence only (advisory)',
        EvidenceClass.NONE: 'no confirmed outcome (unknown)',
    }[evidence]


def _bound_reasons(
    parameters: ParameterTuple, baseline: Baseline, config: SelectionConfig
) -> list[str]:
    """Return why an experience's efforts are outside the schema 2 bounds (none if inside)."""
    if parameters.effort_unit != baseline.parameters.effort_unit:
        return [f'effort unit {parameters.effort_unit} is not {baseline.parameters.effort_unit}']
    reasons = []
    for name, bound in config.bounds.items():
        expected, actual = getattr(baseline.parameters, name), getattr(parameters, name)
        if bound.enabled:
            check = ranged(name, expected, actual, bound, baseline)
            if not check.ok:
                reasons.append(f'{name.replace("_", " ")}: {check.reason}')
        elif (
            actual is None
            or expected is None
            or abs(actual - expected) > 1e-9 * max(1.0, abs(expected))
        ):
            reasons.append(
                f'{name.replace("_", " ")} {actual!r} is not the baseline {expected!r} '
                f'and its bound is disabled ({bound.evidence})'
            )
    return reasons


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

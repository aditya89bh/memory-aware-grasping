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
Negative evidence against a selected tuple (05A C16).

After the medoid selection (C15), the comparable trials that did *not*
succeed are reviewed against the selected tuple. A trial is comparable
when it passed the similarity, coverage, validity, compatibility and
duplicate gates (``EligibilityEntry.comparable``). No causation is
assumed: a failure is evidence that a context and a tuple did not work
once, not that the tuple caused it.

- A comparable **confirmed failure** whose tuple is within
  ``conflict_radius`` (the selection distance) of the selected tuple
  puts the evidence in *conflict*: confirmed successes and a confirmed
  failure for practically the same tuple and context. The conflict
  cannot be resolved without assuming a cause, so memory falls back to
  the baseline. It does not pick another tuple to avoid the failure:
  that would treat the failure's parameters as its cause.
- A comparable trial with **unresolved conflicting** direct evidence
  within the radius is a conflict in the same way.
- A failure or conflict farther away is recorded as **cautionary** only.
- A comparable failure whose tuple cannot be compared (a missing value,
  other units) cannot be ruled out, so it is treated as a conflict.
- **Indirect negative** evidence is **advisory**: it is recorded with its
  distance and never blocks, steers or supports a recommendation.
"""

from __future__ import annotations

from dataclasses import dataclass

from grasping_control.memory.eligibility import EligibilityEntry, NEGATIVE
from grasping_control.memory.medoid import (
    incomplete,
    MedoidSelection,
    normalisers,
    tuple_distance,
)
from grasping_control.memory.outcome import EvidenceClass
from grasping_control.memory.parameters import ParameterTuple
from grasping_control.memory.selection_config import SelectionConfig

NEGATIVE_EVIDENCE_VERSION = 'memory-negative-evidence/1'
CONFLICT, CAUTIONARY, ADVISORY = 'conflict', 'cautionary', 'advisory'


@dataclass(frozen=True)
class NegativeFinding:
    """One comparable trial's negative evidence and its verdict."""

    entry: EligibilityEntry
    evidence: EvidenceClass
    distance: float | None  # to the selected tuple; None if not comparable
    verdict: str  # conflict, cautionary or advisory
    reason: str

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'experience_id': self.entry.ranked.experience_id,
            'trial_ref': self.entry.ranked.trial.experience.trial_ref,
            'evidence': self.evidence.value,
            'distance': self.distance,
            'verdict': self.verdict,
            'reason': self.reason,
        }


@dataclass(frozen=True)
class NegativeReview:
    """The negative evidence reviewed against the selected tuple."""

    selection: MedoidSelection
    findings: tuple[NegativeFinding, ...]
    conflict_radius: float
    reasons: tuple[str, ...]
    version: str = NEGATIVE_EVIDENCE_VERSION

    @property
    def conflicts(self) -> tuple[NegativeFinding, ...]:
        """Return the findings that put the evidence in conflict."""
        return tuple(f for f in self.findings if f.verdict == CONFLICT)

    @property
    def parameters(self) -> ParameterTuple | None:
        """Return the selected tuple if no conflict blocks it (None: baseline)."""
        return None if self.conflicts else self.selection.parameters

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'version': self.version,
            'conflict_radius': self.conflict_radius,
            'blocked': bool(self.conflicts),
            'findings': [f.to_dict() for f in self.findings],
            'reasons': list(self.reasons),
            'note': 'no causation is assumed from negative evidence',
        }


def review_negative_evidence(
    selection: MedoidSelection, config: SelectionConfig
) -> NegativeReview:
    """Return the comparable negative evidence's verdicts on the selected tuple."""
    radius = config.conflict_radius
    chosen = selection.parameters
    if chosen is None:
        return NegativeReview(selection, (), radius, ('no tuple selected',))
    base = selection.eligibility.baseline.parameters
    norms = normalisers(base, dict(config.distance_scales))  # checked by the selection
    findings = []
    for entry in selection.eligibility.entries:
        if not entry.comparable:
            continue
        evidence = entry.evidence
        if entry.role == NEGATIVE:
            kind = (
                'comparable simulation-supervised failure'
                if evidence is EvidenceClass.SUPERVISED_FAILURE
                else 'comparable confirmed failure'
            )
        elif evidence is EvidenceClass.UNRESOLVED_CONFLICT:
            kind = 'comparable unresolved conflicting evidence'
        elif evidence is EvidenceClass.INDIRECT_NEGATIVE:
            kind = 'comparable indirect negative evidence'
        else:
            continue
        problem = incomplete(entry.parameters, base)
        distance = None if problem else tuple_distance(chosen, entry.parameters, norms)
        if evidence is EvidenceClass.INDIRECT_NEGATIVE:
            verdict, reason = ADVISORY, f'{kind}: advisory only'
        elif distance is None:
            verdict, reason = CONFLICT, f'{kind}: its tuple cannot be compared ({problem})'
        elif distance <= radius:
            verdict = CONFLICT
            reason = (
                f'{kind} at distance {distance:.3g} within {radius:g} of the selected '
                'tuple: unresolvable without assuming a cause'
            )
        else:
            verdict = CAUTIONARY
            reason = f'{kind} at distance {distance:.3g} beyond {radius:g}: cautionary'
        findings.append(NegativeFinding(entry, evidence, distance, verdict, reason))
    conflicts = sum(1 for f in findings if f.verdict == CONFLICT)
    if conflicts:
        summary = f'{conflicts} conflicting negative finding(s): fall back to the baseline'
    else:
        summary = f'{len(findings)} negative finding(s), none in conflict with the selection'
    return NegativeReview(selection, tuple(findings), radius, (summary,))

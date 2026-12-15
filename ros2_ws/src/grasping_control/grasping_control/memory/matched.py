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
The matched fixed-parameter comparator (05B C15).

Protocol section 2.1: one initial effort per gripper, chosen once from
the **same frozen history and confirmations** the memory-aware policy
reads, used for every evaluation trial of that gripper with no object or
environment context. Rule, declared before any evaluation:

- candidates: the gripper's collection grid values;
- score: confirmed successes / all history trials of the gripper at that
  value. Every trial counts in the denominator: unknown, unconfirmed,
  indirect, conflicting and failed trials alike. A confirmed success is a
  trial whose evidence resolves to ``confirmed_success``
  (grasping_control.memory.outcome.resolve) from the stored confirmations
  and the application's own direct evidence; evaluator labels are never
  read;
- the highest share wins; ties (within 1e-12) go to the value closest to
  the frozen baseline, then to the lower value.

Under the simulation-supervised policy (05F C15, ADR 0006;
``evidence=SUPERVISED_EVIDENCE``), a success is counted exactly as the
memory-aware arm counts one under memory-eligibility/2+sim-supervised: a
``confirmed_success``, or, for a trial with no confirmed evidence, a valid
offline supervisory label of success (criterion v2). The rule, the
denominator and the tie-break are unchanged; the record names the evidence
and keeps confirmed and supervised successes apart.

With an evidence-quality index (06B C07; ``evidence_quality``,
``evidence-quality/1``), only qualified trials count, in the numerator and
the denominator alike: a trial whose own label is invalid or whose
five-effort sweep is incomplete is set apart (``unqualified_trials``), as
the memory-aware arm sets it apart under
memory-eligibility/3+evidence-quality. Nothing else changes.

Trials at an effort off the grid are not candidates and are counted
apart. With no history trial at all, every share is 0 and the tie rule
selects the baseline.
"""

from __future__ import annotations

from collections import defaultdict
from collections.abc import Sequence
from dataclasses import dataclass

from grasping_control.memory.confirmation import Confirmation
from grasping_control.memory.evidence_quality import EvidenceQualityIndex
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import HistorySource
from grasping_control.memory.outcome import EvidenceClass, resolve
from grasping_control.memory.store import ExperienceFilter
from grasping_control.memory.supervision import SupervisoryLabel

COMPARATOR = 'adaptive-matched-fixed-comparator/1'
TIE = 1e-12
CONFIRMED_EVIDENCE = 'confirmed'
SUPERVISED_EVIDENCE = 'confirmed or simulation-supervised (memory-eligibility/2+sim-supervised)'
QUALIFIED_EVIDENCE = (
    'confirmed or simulation-supervised, qualified trials only '
    '(memory-eligibility/3+evidence-quality)'
)


@dataclass(frozen=True)
class Candidate:
    """One grid value and its record in the history."""

    effort: float
    trials: int
    confirmed_successes: int
    supervised_successes: int = 0  # counted only under the supervised evidence

    @property
    def share(self) -> float:
        """Return the successes over the trials (0 without trials)."""
        successes = self.confirmed_successes + self.supervised_successes
        return successes / self.trials if self.trials else 0.0


@dataclass(frozen=True)
class MatchedChoice:
    """The comparator's initial effort for one gripper, and why."""

    gripper: str
    unit: str
    baseline: float
    effort: float
    candidates: tuple[Candidate, ...]
    off_grid_trials: int
    history_sha256: str = ''
    comparator: str = COMPARATOR
    evidence: str = CONFIRMED_EVIDENCE
    unqualified_trials: int = 0  # set apart by the evidence-quality rule, if applied

    def to_record(self) -> dict[str, object]:
        """Return the JSON-compatible record of the choice."""
        supervised = self.evidence != CONFIRMED_EVIDENCE
        return {
            'comparator': self.comparator,
            **({'evidence': self.evidence} if supervised else {}),
            'gripper': self.gripper,
            'unit': self.unit,
            'baseline': self.baseline,
            'effort': self.effort,
            'history_sha256': self.history_sha256,
            'off_grid_trials': self.off_grid_trials,
            **(
                {'unqualified_trials': self.unqualified_trials}
                if self.evidence == QUALIFIED_EVIDENCE
                else {}
            ),
            'candidates': [
                {
                    'effort': c.effort,
                    'trials': c.trials,
                    'confirmed_successes': c.confirmed_successes,
                    **({'supervised_successes': c.supervised_successes} if supervised else {}),
                    'share': c.share,
                }
                for c in self.candidates
            ],
            'rule': 'highest confirmed-success share over all history trials '
            '(unknown in the denominator); ties: closest to baseline, then lower',
            'context': 'none: one value per gripper',
        }


def _rank(candidate: Candidate, baseline: float) -> tuple[float, float, float]:
    return (-candidate.share, abs(candidate.effort - baseline), candidate.effort)


def choose(
    experiences: Sequence[Experience],
    confirmations: Sequence[Confirmation],
    gripper: str,
    grid: Sequence[float],
    baseline: float,
    unit: str,
    history_sha256: str = '',
    labels: Sequence[SupervisoryLabel] | None = None,
    quality: EvidenceQualityIndex | None = None,
) -> MatchedChoice:
    """
    Return the matched initial effort for ``gripper`` from a history.

    With ``labels`` (the history's supervisory labels), successes are counted
    under the simulation-supervised evidence; with ``quality`` as well, only
    qualified trials count (module docstring).
    """
    if quality is not None and labels is None:
        raise ValueError('the evidence-quality rule applies to the supervised evidence')
    if not grid:
        raise ValueError('no candidate values')
    by_trial: dict[str, list[Confirmation]] = defaultdict(list)
    for confirmation in confirmations:
        by_trial[confirmation.trial_ref].append(confirmation)
    trials = dict.fromkeys(grid, 0)
    successes = dict.fromkeys(grid, 0)
    supervised = dict.fromkeys(grid, 0)
    by_experience = {label.experience_id: label for label in labels or ()}
    off_grid = unqualified = 0
    for experience in experiences:
        if experience.hardware.gripper_id != gripper:
            continue
        if quality is not None and not quality.qualify(experience.experience_id).qualified:
            unqualified += 1
            continue
        effort = experience.initial_parameters.effort
        value = next((g for g in grid if effort is not None and abs(g - effort) <= 1e-9), None)
        if value is None:
            off_grid += 1
            continue
        trials[value] += 1
        resolution = resolve(experience, by_trial.get(experience.trial_ref, []))
        if resolution.evidence_class is EvidenceClass.CONFIRMED_SUCCESS:
            successes[value] += 1
        elif labels is not None and resolution.evidence_class is EvidenceClass.NONE:
            label = by_experience.get(experience.experience_id)
            if (
                label is not None
                and label.trial_ref == experience.trial_ref
                and label.usable
                and label.supervisory_outcome is not None
                and label.supervisory_outcome.value == 'success'
            ):
                supervised[value] += 1
    candidates = tuple(Candidate(g, trials[g], successes[g], supervised[g]) for g in grid)
    best = min(candidates, key=lambda c: _rank(c, baseline))
    tied = [c for c in candidates if abs(c.share - best.share) <= TIE]
    chosen = min(tied, key=lambda c: (abs(c.effort - baseline), c.effort))
    return MatchedChoice(
        gripper,
        unit,
        baseline,
        chosen.effort,
        candidates,
        off_grid,
        history_sha256,
        evidence=(
            CONFIRMED_EVIDENCE
            if labels is None
            else SUPERVISED_EVIDENCE
            if quality is None
            else QUALIFIED_EVIDENCE
        ),
        unqualified_trials=unqualified,
    )


def choose_from_history(
    history: HistorySource,
    gripper: str,
    grid: Sequence[float],
    baseline: float,
    unit: str,
    history_sha256: str = '',
    supervised: bool = False,
    quality: EvidenceQualityIndex | None = None,
) -> MatchedChoice:
    """Return the matched choice from every experience and confirmation a history holds."""
    found = [e for e, _ in history.find_as_of(ExperienceFilter(gripper_id=gripper), float('inf'))]
    confirmations = [s.confirmation for s in history.confirmations()]
    labels = None
    if supervised:
        reader = getattr(history, 'supervisory_labels', None)
        if reader is None:
            raise ValueError('a supervised choice needs a history with supervisory labels')
        labels = [stored.label for stored in reader()]
    return choose(
        found, confirmations, gripper, grid, baseline, unit, history_sha256, labels, quality
    )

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
Historical evidence as of a decision time (05A C08).

A memory decision made at ``decision_time`` (wall clock, s since the
epoch) may use only what the application had *before* it:

- an experience counts only if the store had it by then (``inserted_at``)
  **and** its trial had finished by then (``execution.finished_at``; for a
  migrated version-1 experience, which has no finish time, its start plus
  its duration);
- a confirmation counts only if the store had accepted it by then
  (``stored_at``) and it had been observed and received by then;
- the current trial is never history: its reference is excluded even if
  something about it were stored (same-trial leakage).

Everything else is *future* for this decision and is not read into the
snapshot; the snapshot reports how many experiences were left out and
why. Each historical trial's evidence is classified (``outcome.resolve``)
from its as-of confirmations only, so a confirmation that arrives later
cannot change an earlier decision's evidence.
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass, field
import math
from typing import Protocol

from grasping_control.memory.confirmation import Confirmation
from grasping_control.memory.experience import Experience
from grasping_control.memory.outcome import OutcomeResolution, resolve
from grasping_control.memory.store import ExperienceFilter

HISTORY_VERSION = 'as-of-history/1'


class HistoryError(ValueError):
    """A history request is malformed."""


class _StoredConfirmation(Protocol):
    @property
    def confirmation(self) -> Confirmation: ...

    @property
    def stored_at(self) -> float: ...


class HistorySource(Protocol):
    """What the as-of history reads (SqliteExperienceStore provides it)."""

    def find_as_of(
        self, selection: ExperienceFilter, stored_by: float
    ) -> Sequence[tuple[Experience, float]]:
        """Return the matching experiences stored by ``stored_by``, with insertion times."""
        ...

    def count_stored_after(self, selection: ExperienceFilter, stored_after: float) -> int:
        """Return how many matching experiences were stored later."""
        ...

    def confirmations(
        self, trial_ref: str | None = None, stored_by: float | None = None
    ) -> Sequence[_StoredConfirmation]:
        """Return the stored confirmations in storage order, as of ``stored_by``."""
        ...


@dataclass(frozen=True)
class HistoricalTrial:
    """One past trial as the application knew it at the decision time."""

    experience: Experience
    inserted_at: float
    confirmations: tuple[Confirmation, ...]  # as of the decision, in storage order
    resolution: OutcomeResolution


@dataclass(frozen=True)
class HistorySnapshot:
    """The history available to one decision."""

    decision_time: float
    current_trial_ref: str | None
    trials: tuple[HistoricalTrial, ...]
    # Left out, by reason: 'stored_after_decision', 'finished_after_decision',
    # 'current_trial'.
    excluded: dict[str, int] = field(default_factory=dict)
    future_confirmations: int = 0  # confirmations stored, observed or received later
    version: str = HISTORY_VERSION

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible summary (for decision audit records)."""
        return {
            'version': self.version,
            'decision_time': self.decision_time,
            'current_trial_ref': self.current_trial_ref,
            'experience_ids': [t.experience.experience_id for t in self.trials],
            'excluded': dict(sorted(self.excluded.items())),
            'future_confirmations': self.future_confirmations,
        }


def finished_by(experience: Experience) -> float:
    """Return the wall-clock time the trial had finished by."""
    finished = experience.execution.finished_at
    if finished is not None:
        return finished
    return experience.recorded_at + experience.execution.duration_s


def history_as_of(
    source: HistorySource,
    decision_time: float,
    selection: ExperienceFilter | None = None,
    current_trial_ref: str | None = None,
) -> HistorySnapshot:
    """Return the history ``source`` held for a decision at ``decision_time``."""
    if not math.isfinite(decision_time):
        raise HistoryError('the decision time must be finite')
    selection = selection or ExperienceFilter()
    excluded: Counter[str] = Counter()
    later = source.count_stored_after(selection, decision_time)
    if later:
        excluded['stored_after_decision'] = later
    candidates = []
    for experience, inserted_at in source.find_as_of(selection, decision_time):
        if experience.trial_ref == current_trial_ref:
            excluded['current_trial'] += 1
        elif finished_by(experience) > decision_time:
            excluded['finished_after_decision'] += 1
        else:
            candidates.append((experience, inserted_at))
    by_trial: dict[str, list[Confirmation]] = {}
    future = 0
    for stored in source.confirmations():
        confirmation = stored.confirmation
        if (
            stored.stored_at > decision_time
            or confirmation.received_at > decision_time
            or confirmation.observed_at > decision_time
        ):
            future += 1
            continue
        by_trial.setdefault(confirmation.trial_ref, []).append(confirmation)
    trials = []
    for experience, inserted_at in candidates:
        confirmations = tuple(
            c
            for c in by_trial.get(experience.trial_ref, ())
            if c.experience_id == experience.experience_id
        )
        trials.append(
            HistoricalTrial(
                experience, inserted_at, confirmations, resolve(experience, confirmations)
            )
        )
    return HistorySnapshot(
        decision_time=decision_time,
        current_trial_ref=current_trial_ref,
        trials=tuple(trials),
        excluded=dict(excluded),
        future_confirmations=future,
    )

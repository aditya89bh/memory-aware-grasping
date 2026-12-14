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
Ranking of compatible historical experiences (05A C12).

``retrieve`` ranks the as-of history of a decision (``history``) for a
pre-grasp query (``scoring.GraspQuery``):

1. every historical trial is checked for hardware compatibility and
   policy acceptance (``compatibility``); incompatible ones are rejected
   with every failed check;
2. compatible ones are scored (``scoring``);
3. they are ordered deterministically: higher score, then higher coverage,
   then the more recent finish, then the experience id (lexicographic), so
   equal inputs always give the same order whatever the storage order;
4. the top ``k`` (configuration: 5) are retrieved; the others are rejected
   as beyond the top ``k``, with their rank.

Each retrieved experience reports its score, coverage, per-attribute
contributions, missing attributes, its outcome evidence class and
reliability (``outcome``), its compatibility checks and policy identity,
and why it was selected. Retrieval recommends nothing: the eligibility
gates and the parameter selection (C14-C17) decide what, if anything, a
retrieved experience contributes. Outcome evidence plays no part in the
ranking.
"""

from __future__ import annotations

from dataclasses import dataclass

from grasping_control.memory.compatibility import (
    check_compatibility,
    CompatibilityResult,
    CompatibilityRules,
)
from grasping_control.memory.history import finished_by, HistoricalTrial, HistorySnapshot
from grasping_control.memory.scoring import GraspQuery, Score, score, SCORING_VERSION
from grasping_control.memory.selection_config import SelectionConfig

RETRIEVAL_VERSION = 'memory-retrieval/1'
ORDER = 'score desc, coverage desc, finished_at desc, experience_id asc'


class RetrievalError(ValueError):
    """A retrieval request is inconsistent."""


@dataclass(frozen=True)
class RankedExperience:
    """A compatible historical trial with its score and position."""

    rank: int  # 1-based among the compatible trials
    trial: HistoricalTrial
    score: Score
    compatibility: CompatibilityResult
    reasons: tuple[str, ...]

    @property
    def experience_id(self) -> str:
        """Return the experience id."""
        return self.trial.experience.experience_id

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible explanation."""
        experience = self.trial.experience
        return {
            'rank': self.rank,
            'experience_id': experience.experience_id,
            'trial_ref': experience.trial_ref,
            'finished_by': finished_by(experience),
            'score': self.score.score,
            'coverage': self.score.coverage,
            'missing': list(self.score.missing),
            'components': [c.to_dict() for c in self.score.components],
            'evidence': {
                'class': self.trial.resolution.evidence_class.value,
                'admissible': self.trial.resolution.admissible,
                'label': self.trial.resolution.label.value,
                'synthetic': self.trial.resolution.synthetic,
                'application_reliability': experience.outcome.reliability.value,
                'observations_valid': experience.measurement_validity.valid,
            },
            'compatibility': self.compatibility.to_dict(),
            'reasons': list(self.reasons),
        }


@dataclass(frozen=True)
class RejectedExperience:
    """A historical trial not retrieved, and why."""

    experience_id: str
    trial_ref: str
    stage: str  # 'compatibility' or 'ranking'
    reasons: tuple[str, ...]
    rank: int | None = None  # for trials beyond the top k

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'experience_id': self.experience_id,
            'trial_ref': self.trial_ref,
            'stage': self.stage,
            'rank': self.rank,
            'reasons': list(self.reasons),
        }


@dataclass(frozen=True)
class RetrievalResult:
    """The retrieved top-k, the rejected trials and what produced them."""

    query: GraspQuery
    retrieved: tuple[RankedExperience, ...]
    rejected: tuple[RejectedExperience, ...]
    history: HistorySnapshot
    config: SelectionConfig
    rules: CompatibilityRules
    version: str = RETRIEVAL_VERSION

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible record (for the decision audit trail)."""
        return {
            'version': self.version,
            'scoring': SCORING_VERSION,
            'order': ORDER,
            'k': self.config.k,
            'config': self.config.identity(),
            'compatibility_rules': self.rules.to_dict(),
            'query': self.query.to_dict(),
            'history': self.history.to_dict(),
            'retrieved': [r.to_dict() for r in self.retrieved],
            'rejected': [r.to_dict() for r in self.rejected],
        }


def retrieve(
    query: GraspQuery,
    history: HistorySnapshot,
    config: SelectionConfig,
    rules: CompatibilityRules | None = None,
) -> RetrievalResult:
    """Return the top-k compatible historical trials for ``query``, explained."""
    rules = rules or CompatibilityRules()
    if history.decision_time != query.decision_time:
        raise RetrievalError('the history is not the query decision time')
    if query.trial_ref is not None and history.current_trial_ref != query.trial_ref:
        raise RetrievalError('the history does not exclude the query trial')
    rejected: list[RejectedExperience] = []
    scored: list[tuple[HistoricalTrial, Score, CompatibilityResult]] = []
    for trial in history.trials:
        experience = trial.experience
        if experience.trial_ref == query.trial_ref:
            raise RetrievalError('the query trial is in its own history')
        compatibility = check_compatibility(query.hardware, experience, rules)
        if not compatibility.compatible:
            rejected.append(
                RejectedExperience(
                    experience.experience_id,
                    experience.trial_ref,
                    'compatibility',
                    compatibility.reasons,
                )
            )
            continue
        scored.append((trial, score(query, experience, config), compatibility))
    scored.sort(
        key=lambda item: (
            -item[1].score,
            -item[1].coverage,
            -finished_by(item[0].experience),
            item[0].experience.experience_id,
        )
    )
    retrieved = []
    for position, (trial, result, compatibility) in enumerate(scored, start=1):
        experience = trial.experience
        if position > config.k:
            rejected.append(
                RejectedExperience(
                    experience.experience_id,
                    experience.trial_ref,
                    'ranking',
                    (f'rank {position} of {len(scored)} compatible: beyond the top {config.k}',),
                    position,
                )
            )
            continue
        reasons = (
            f'rank {position} of {len(scored)} compatible ({ORDER})',
            f'score {result.score:.3f}, coverage {result.coverage:.3f}',
            f'missing: {", ".join(result.missing) or "none"}',
            f'evidence {trial.resolution.evidence_class.value} (not used in the ranking)',
        )
        retrieved.append(RankedExperience(position, trial, result, compatibility, reasons))
    return RetrievalResult(query, tuple(retrieved), tuple(rejected), history, config, rules)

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
The memory recommendation for one trial (05A C14-C17).

``recommend`` runs, before the grasp and with only pre-grasp
information, the whole decision:

1. the history as of the decision time (C08; the present trial and
   anything stored, finished, observed or received later excluded);
2. compatibility and structured similarity, top k (C10-C12);
3. the eligibility gates (C14);
4. the similarity-weighted medoid of the supporting tuples (C15);
5. the negative evidence review (C16);
6. the parameter constraints (C17).

The result names its source: ``memory`` with the selected observed tuple
when every stage passed, otherwise ``adaptive_frozen`` with the frozen
baseline's parameters, unchanged, and the reasons. Memory is optional:
if the history cannot be read (a database error, a malformed record) the
decision falls back to the baseline and records why; it never raises
into the controller. Errors in the caller's own arguments (a baseline
for other hardware) are programming errors and do raise.
"""

from __future__ import annotations

from dataclasses import dataclass

from grasping_control.memory.compatibility import CompatibilityRules
from grasping_control.memory.constraints import constrain, ConstraintResult
from grasping_control.memory.eligibility import assess_eligibility, Eligibility
from grasping_control.memory.eligibility_policy import EligibilityPolicy
from grasping_control.memory.history import history_as_of, HistorySource
from grasping_control.memory.medoid import MedoidSelection, select_medoid
from grasping_control.memory.negative import NegativeReview, review_negative_evidence
from grasping_control.memory.parameters import Baseline, ParameterTuple
from grasping_control.memory.retrieval import RetrievalResult, retrieve
from grasping_control.memory.scoring import GraspQuery
from grasping_control.memory.selection_config import SelectionConfig

RECOMMENDATION_VERSION = 'memory-recommendation/1'
MEMORY, BASELINE = 'memory', 'adaptive_frozen'


@dataclass(frozen=True)
class Recommendation:
    """The initial parameters for one trial and how they were decided."""

    query: GraspQuery
    baseline: Baseline
    parameters: ParameterTuple
    source: str  # memory or adaptive_frozen
    reasons: tuple[str, ...]  # why memory was used, or every fallback reason
    config: dict[str, str]
    retrieval: RetrievalResult | None = None
    eligibility: Eligibility | None = None
    selection: MedoidSelection | None = None
    review: NegativeReview | None = None
    constraints: ConstraintResult | None = None
    version: str = RECOMMENDATION_VERSION

    @property
    def uses_memory(self) -> bool:
        """Return whether the parameters come from memory."""
        return self.source == MEMORY

    @property
    def experience_id(self) -> str | None:
        """Return the experience whose observed tuple is recommended."""
        if not self.uses_memory or self.selection is None or self.selection.chosen is None:
            return None
        return self.selection.chosen.experience_id

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'version': self.version,
            'source': self.source,
            'experience_id': self.experience_id,
            'parameters': self.parameters.to_dict(),
            'baseline': self.baseline.to_dict(),
            'reasons': list(self.reasons),
            'config': dict(self.config),
            'query': self.query.to_dict(),
            'retrieval': self.retrieval.to_dict() if self.retrieval else None,
            'eligibility': self.eligibility.to_dict() if self.eligibility else None,
            'selection': self.selection.to_dict() if self.selection else None,
            'negative_evidence': self.review.to_dict() if self.review else None,
            'constraints': self.constraints.to_dict() if self.constraints else None,
        }


def recommend(
    source: HistorySource,
    query: GraspQuery,
    baseline: Baseline,
    config: SelectionConfig,
    rules: CompatibilityRules | None = None,
    policy: EligibilityPolicy | None = None,
) -> Recommendation:
    """
    Return the recommended initial parameters for the trial ``query`` describes.

    ``policy`` names an eligibility policy other than memory-eligibility/1
    (``eligibility_policy``); with the simulation-supervised one, the history
    carries its as-of offline labels.
    """
    hardware = query.hardware
    if (hardware.gripper_id, hardware.backend_id) != (baseline.gripper, baseline.backend):
        raise ValueError(
            f'the baseline is for {baseline.gripper}/{baseline.backend}, '
            f'the query for {hardware.gripper_id}/{hardware.backend_id}'
        )
    category = query.object_context.get('category')
    declared = category.value if category is not None and category.available else None
    if declared != baseline.category:
        raise ValueError(
            f'the baseline is for category {baseline.category!r}, the query declares {declared!r}'
        )
    identity = config.identity()

    def fallback(reason: str, **stages: object) -> Recommendation:
        return Recommendation(
            query,
            baseline,
            baseline.parameters,
            BASELINE,
            (reason,),
            identity,
            **stages,  # type: ignore[arg-type]
        )

    try:
        if policy is not None:
            policy.check(config)
        history = history_as_of(
            source, query.decision_time, None, query.trial_ref, supervised=policy is not None
        )
        retrieval = retrieve(query, history, config, rules)
    except Exception as error:
        return fallback(f'memory unavailable: {type(error).__name__}: {error}')
    eligibility = assess_eligibility(retrieval, baseline, config, policy)
    stages: dict[str, object] = {'retrieval': retrieval, 'eligibility': eligibility}
    if not eligibility.active:
        return fallback('insufficient evidence: ' + '; '.join(eligibility.reasons), **stages)
    selection = select_medoid(eligibility, config)
    stages['selection'] = selection
    if selection.parameters is None:
        return fallback('no tuple selected: ' + '; '.join(selection.reasons), **stages)
    review = review_negative_evidence(selection, config)
    stages['review'] = review
    if review.parameters is None:
        return fallback('conflicting negative evidence: ' + '; '.join(review.reasons), **stages)
    constraints = constrain(review.parameters, baseline, config)
    stages['constraints'] = constraints
    if constraints.parameters is None:
        violated = '; '.join(f'{c.name}: {c.reason}' for c in constraints.violations)
        return fallback(f'outside the validated limits: {violated}', **stages)
    return Recommendation(
        query,
        baseline,
        constraints.parameters,
        MEMORY,
        (*eligibility.reasons, *selection.reasons, *review.reasons),
        identity,
        retrieval,
        eligibility,
        selection,
        review,
        constraints,
    )

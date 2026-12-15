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
Outcome evidence classification of one trial (05A C07).

``resolve`` combines a trial's experience (the application's own outcome
evidence, unchanged) with the confirmations of that trial that are
available, and classifies the evidence:

- ``confirmed_success`` / ``confirmed_failure``: established by *direct*
  evidence of the physical outcome: the application's own direct
  retention measurement, or a standing confirmation with ``direct``
  reliability and an established grasp causality. These, and only these,
  may support automatic recommendations (``admissible``);
- ``indirect_positive`` / ``indirect_negative``: only indirect evidence (a
  confirmation with ``indirect`` reliability; a potential-loss indication
  in the finger positions). Advisory only: never admissible;
- ``unresolved_conflict``: confirmed evidence of both success and failure
  (different sources disagree, or a confirmation contradicts the
  application's direct measurement). The grasp outcome stays UNKNOWN and
  nothing is chosen between them;
- ``none``: no outcome evidence at all.

What is never evidence of an outcome: command acknowledgement or
completion (a succeeded command), a closing that stalled or reached its
target, the absence of a loss indication, and a confirmation whose grasp
causality is ambiguous (a task failure possibly not caused by the grasp:
UNKNOWN, recorded as ambiguous). Superseded (amended) confirmations are
kept in the history but do not count; only each source's standing one
does. A resolution resting on synthetic fixtures says so (``synthetic``).
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum

from grasping_control.memory.confirmation import Confirmation, GraspCausality
from grasping_control.memory.evidence import OutcomeLabel, Reliability
from grasping_control.memory.experience import Experience

RESOLUTION_VERSION = 'outcome-resolution/1'


class OutcomeResolutionError(ValueError):
    """Confirmations given for a resolution do not belong to the trial."""


class EvidenceClass(Enum):
    """The class of a trial's outcome evidence."""

    CONFIRMED_SUCCESS = 'confirmed_success'
    CONFIRMED_FAILURE = 'confirmed_failure'
    INDIRECT_POSITIVE = 'indirect_positive'
    INDIRECT_NEGATIVE = 'indirect_negative'
    UNRESOLVED_CONFLICT = 'unresolved_conflict'
    NONE = 'none'
    # Offline simulation supervision (ADR 0006): assigned only by the
    # eligibility policy memory-eligibility/2+sim-supervised, never by
    # ``resolve``; not admissible under memory-eligibility/1.
    SUPERVISED_SUCCESS = 'supervised_success'
    SUPERVISED_FAILURE = 'supervised_failure'


ADMISSIBLE = (EvidenceClass.CONFIRMED_SUCCESS, EvidenceClass.CONFIRMED_FAILURE)


@dataclass(frozen=True)
class OutcomeResolution:
    """A trial's resolved grasp outcome and what it rests on."""

    trial_ref: str
    experience_id: str
    label: OutcomeLabel
    evidence_class: EvidenceClass
    supporting: tuple[str, ...]  # confirmation ids (and 'application:direct') it rests on
    contradicting: tuple[str, ...]  # confirmed evidence of the other outcome (conflicts)
    indirect: tuple[str, ...]  # advisory indirect evidence, described
    ambiguous: tuple[str, ...]  # confirmations with ambiguous grasp causality
    superseded: tuple[str, ...]  # amended confirmations (kept, not counted)
    synthetic: bool  # rests on at least one synthetic fixture
    reasons: tuple[str, ...]
    version: str = RESOLUTION_VERSION

    @property
    def admissible(self) -> bool:
        """Return whether this evidence may support automatic recommendations."""
        return self.evidence_class in ADMISSIBLE

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form (for decision audit records)."""
        return {
            'version': self.version,
            'trial_ref': self.trial_ref,
            'experience_id': self.experience_id,
            'label': self.label.value,
            'evidence_class': self.evidence_class.value,
            'admissible': self.admissible,
            'supporting': list(self.supporting),
            'contradicting': list(self.contradicting),
            'indirect': list(self.indirect),
            'ambiguous': list(self.ambiguous),
            'superseded': list(self.superseded),
            'synthetic': self.synthetic,
            'reasons': list(self.reasons),
        }


APPLICATION_DIRECT = 'application:direct_retention_measurement'


def standing(confirmations: Sequence[Confirmation]) -> tuple[Confirmation, ...]:
    """Return the confirmations no other one in ``confirmations`` amends, in order."""
    amended = {c.amends for c in confirmations if c.amends is not None}
    return tuple(c for c in confirmations if c.confirmation_id not in amended)


def resolve(experience: Experience, confirmations: Sequence[Confirmation]) -> OutcomeResolution:
    """
    Return the classification of ``experience``'s outcome evidence.

    ``confirmations`` are the trial's confirmations available to the
    caller (as of its decision time, C08), in the order they were stored.
    Raise OutcomeResolutionError for a confirmation of another trial.
    """
    for confirmation in confirmations:
        if (confirmation.trial_ref, confirmation.experience_id) != (
            experience.trial_ref,
            experience.experience_id,
        ):
            raise OutcomeResolutionError(f'{confirmation.confirmation_id} confirms another trial')
    current = standing(confirmations)
    superseded = tuple(c.confirmation_id for c in confirmations if c not in current)
    confirmed: dict[OutcomeLabel, list[str]] = {OutcomeLabel.SUCCESS: [], OutcomeLabel.FAILURE: []}
    indirect: dict[OutcomeLabel, list[str]] = {OutcomeLabel.SUCCESS: [], OutcomeLabel.FAILURE: []}
    ambiguous: list[str] = []
    synthetic: set[str] = set()
    reasons: list[str] = []
    # The application's own outcome evidence, unchanged: only a direct
    # retention measurement establishes an outcome.
    own = experience.outcome
    if own.label is not OutcomeLabel.UNKNOWN and own.reliability is Reliability.DIRECT:
        confirmed[own.label].append(APPLICATION_DIRECT)
    if 'potential_loss' in own.indications:
        indirect[OutcomeLabel.FAILURE].append('application:potential_loss_indication')
    for confirmation in current:
        identifier = confirmation.confirmation_id
        if confirmation.grasp_causality is not GraspCausality.ESTABLISHED:
            ambiguous.append(identifier)
            continue
        label = confirmation.grasp_outcome()
        if confirmation.reliability is Reliability.DIRECT:
            confirmed[label].append(identifier)
        else:
            indirect[label].append(identifier)
        if confirmation.synthetic:
            synthetic.add(identifier)
    success, failure = confirmed[OutcomeLabel.SUCCESS], confirmed[OutcomeLabel.FAILURE]
    if ambiguous:
        reasons.append(f'{len(ambiguous)} confirmation(s) with ambiguous grasp causality')
    if superseded:
        reasons.append(f'{len(superseded)} superseded confirmation(s) not counted')
    if success and failure:
        label, evidence_class = OutcomeLabel.UNKNOWN, EvidenceClass.UNRESOLVED_CONFLICT
        supporting, contradicting = tuple(success), tuple(failure)
        reasons.append('confirmed evidence of both success and failure: unresolved')
    elif success or failure:
        label = OutcomeLabel.SUCCESS if success else OutcomeLabel.FAILURE
        evidence_class = (
            EvidenceClass.CONFIRMED_SUCCESS if success else EvidenceClass.CONFIRMED_FAILURE
        )
        supporting, contradicting = tuple(success or failure), ()
        opposite = indirect[OutcomeLabel.FAILURE if success else OutcomeLabel.SUCCESS]
        if opposite:
            reasons.append(f'indirect evidence of the other outcome: {len(opposite)} (advisory)')
        reasons.append(f'confirmed {label.value} by direct evidence')
    else:
        label = OutcomeLabel.UNKNOWN
        positive, negative = indirect[OutcomeLabel.SUCCESS], indirect[OutcomeLabel.FAILURE]
        if negative:
            evidence_class = EvidenceClass.INDIRECT_NEGATIVE
            reasons.append('only indirect evidence, some of failure (advisory)')
        elif positive:
            evidence_class = EvidenceClass.INDIRECT_POSITIVE
            reasons.append('only indirect evidence of success (advisory)')
        else:
            evidence_class = EvidenceClass.NONE
            reasons.append(
                'no outcome evidence (command execution and its status are not outcome evidence)'
            )
        supporting, contradicting = (), ()
    counted = set(supporting) | set(contradicting)
    if evidence_class in (EvidenceClass.INDIRECT_POSITIVE, EvidenceClass.INDIRECT_NEGATIVE):
        counted = set(indirect[OutcomeLabel.SUCCESS]) | set(indirect[OutcomeLabel.FAILURE])
    return OutcomeResolution(
        trial_ref=experience.trial_ref,
        experience_id=experience.experience_id,
        label=label,
        evidence_class=evidence_class,
        supporting=supporting,
        contradicting=contradicting,
        indirect=tuple(indirect[OutcomeLabel.SUCCESS] + indirect[OutcomeLabel.FAILURE]),
        ambiguous=tuple(ambiguous),
        superseded=superseded,
        synthetic=bool(counted & synthetic),
        reasons=tuple(reasons),
    )

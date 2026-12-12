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
Outcome evidence, reliability and measurement validity of an experience (C26).

An experience keeps the application's own outcome classification
(grasp-outcome-rules) **as it was**: ``success``, ``failure`` or
``unknown``. Nothing here turns ``unknown`` into ``success`` or
``failure``: not command completion, not a reached or stalled closing,
not an aperture series, not the absence of a loss indication, and never
an evaluator's or simulator's verdict.

Reliability states what the label rests on:

- ``direct``: a measurement of the object's retention (a retention
  sensor; none exists in the current simulation). Only direct evidence
  can support ``success`` or ``failure``.
- ``indirect``: only indirect signs (command results, finger positions,
  a potential-loss indication); the label is ``unknown``.
- ``none``: no usable evidence.

Indications (for example a potential loss seen in the finger positions)
are kept beside the label as indirect evidence; they are not outcomes.
Evidence from the evaluator is refused.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from enum import Enum


class EvidenceError(ValueError):
    """Outcome evidence is malformed or claims more than it shows."""


class OutcomeLabel(Enum):
    """The application's outcome classification, unchanged."""

    SUCCESS = 'success'
    FAILURE = 'failure'
    UNKNOWN = 'unknown'


class Reliability(Enum):
    """What an outcome label rests on."""

    DIRECT = 'direct'
    INDIRECT = 'indirect'
    NONE = 'none'


# Evidence types and sources an experience may hold (the application's
# own; grasping_control.application.evidence). 'evaluator' is not one.
EVIDENCE_TYPES = ('command_execution', 'aperture_series', 'object_retention', 'task_context')
EVIDENCE_SOURCES = ('gateway_result', 'joint_states', 'task_declaration', 'retention_sensor')
VALIDITIES = ('measured', 'estimated', 'stale', 'missing', 'invalid', 'declared')
INDICATIONS = ('retained', 'not_retained', 'none')
DIRECT_TYPES = ('object_retention',)


@dataclass(frozen=True)
class EvidenceItem:
    """One piece of the application's evidence (its type, source and validity)."""

    evidence_type: str
    source: str
    validity: str
    indication: str = 'none'

    def __post_init__(self) -> None:
        """Refuse evaluator or unknown evidence."""
        if self.source not in EVIDENCE_SOURCES:
            raise EvidenceError(f"evidence source {self.source!r} is not the application's")
        if self.evidence_type not in EVIDENCE_TYPES:
            raise EvidenceError(f'unknown evidence type {self.evidence_type!r}')
        if self.validity not in VALIDITIES:
            raise EvidenceError(f'unknown validity {self.validity!r}')
        if self.indication not in INDICATIONS:
            raise EvidenceError(f'unknown indication {self.indication!r}')

    @property
    def direct(self) -> bool:
        """Return whether this is a fresh, direct retention measurement."""
        return self.evidence_type in DIRECT_TYPES and self.validity == 'measured'

    def to_dict(self) -> dict[str, str]:
        """Return the JSON-compatible form."""
        return {
            'evidence_type': self.evidence_type,
            'source': self.source,
            'validity': self.validity,
            'indication': self.indication,
        }


@dataclass(frozen=True)
class OutcomeEvidence:
    """The outcome label, what it rests on and the indirect indications."""

    label: OutcomeLabel
    reliability: Reliability
    reason: str
    rule_version: str
    evidence: tuple[EvidenceItem, ...] = ()
    indications: tuple[str, ...] = ()  # e.g. 'potential_loss' (indirect, not an outcome)

    def __post_init__(self) -> None:
        """Keep the label no stronger than its evidence."""
        if not self.reason or not self.rule_version:
            raise EvidenceError('outcome evidence needs a reason and a rule version')
        direct = [e for e in self.evidence if e.direct]
        expected = (
            Reliability.DIRECT
            if direct
            else Reliability.INDIRECT
            if any(e.validity in ('measured', 'estimated') for e in self.evidence)
            else Reliability.NONE
        )
        if self.reliability is not expected:
            raise EvidenceError(
                f'reliability {self.reliability.value} does not match the evidence '
                f'({expected.value})'
            )
        if self.label is OutcomeLabel.UNKNOWN:
            return
        wanted = 'retained' if self.label is OutcomeLabel.SUCCESS else 'not_retained'
        if not any(e.indication == wanted for e in direct):
            raise EvidenceError(
                f'{self.label.value} needs a direct, measured retention measurement '
                f'indicating {wanted}; indirect evidence keeps the outcome unknown'
            )

    @property
    def evidence_types(self) -> tuple[str, ...]:
        """Return the distinct evidence types, sorted."""
        return tuple(sorted({e.evidence_type for e in self.evidence}))

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'label': self.label.value,
            'reliability': self.reliability.value,
            'reason': self.reason,
            'rule_version': self.rule_version,
            'evidence': [e.to_dict() for e in self.evidence],
            'indications': list(self.indications),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> OutcomeEvidence:
        """Return the evidence of :meth:`to_dict`'s output; raise EvidenceError if malformed."""
        try:
            items = data['evidence']
            indications = data['indications']
            assert isinstance(items, Sequence) and isinstance(indications, Sequence)
            return cls(
                OutcomeLabel(data['label']),
                Reliability(data['reliability']),
                str(data['reason']),
                str(data['rule_version']),
                tuple(EvidenceItem(**dict(item)) for item in items),
                tuple(str(i) for i in indications),
            )
        except (KeyError, ValueError, TypeError, AssertionError) as error:
            if isinstance(error, EvidenceError):
                raise
            raise EvidenceError(f'malformed outcome evidence: {error}') from error


def reliability_of(evidence: Sequence[EvidenceItem]) -> Reliability:
    """Return the reliability that ``evidence`` supports."""
    if any(e.direct for e in evidence):
        return Reliability.DIRECT
    if any(e.validity in ('measured', 'estimated') for e in evidence):
        return Reliability.INDIRECT
    return Reliability.NONE


@dataclass(frozen=True)
class MeasurementValidity:
    """How usable the trial's observations were."""

    samples: int
    usable: int
    unusable: int
    aperture_status: str  # e.g. 'estimated' (a free-motion calibration) or 'missing'
    terminated_by_invalid_observations: bool

    def __post_init__(self) -> None:
        """Require consistent counts."""
        if min(self.samples, self.usable, self.unusable) < 0:
            raise EvidenceError('observation counts are not negative')
        if self.usable + self.unusable != self.samples:
            raise EvidenceError('usable and unusable observations add up to the samples')

    @property
    def valid(self) -> bool:
        """Return whether the trial's observations can be relied on at all."""
        return self.usable > 0 and not self.terminated_by_invalid_observations

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'samples': self.samples,
            'usable': self.usable,
            'unusable': self.unusable,
            'aperture_status': self.aperture_status,
            'terminated_by_invalid_observations': self.terminated_by_invalid_observations,
            'valid': self.valid,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> MeasurementValidity:
        """Return the validity of :meth:`to_dict`'s output; raise EvidenceError if malformed."""
        try:
            validity = cls(
                int(str(data['samples'])),
                int(str(data['usable'])),
                int(str(data['unusable'])),
                str(data['aperture_status']),
                bool(data['terminated_by_invalid_observations']),
            )
        except (KeyError, ValueError) as error:
            raise EvidenceError(f'malformed measurement validity: {error}') from error
        if data.get('valid') is not None and bool(data['valid']) != validity.valid:
            raise EvidenceError('stored validity contradicts the counts')
        return validity

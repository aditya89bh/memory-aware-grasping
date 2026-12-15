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
Offline supervisory outcome labels (05E C03), ``offline-supervisory-label/1``.

ADR 0006. A supervisory label is the outcome of a **completed** trial as an
offline evaluator classified it after the trial: here the MuJoCo
evaluator's retention criterion v2. It is a record kind of its own:

- **not** the application's outcome. The experience keeps that unchanged
  (``unknown`` stays ``unknown``); the label copies it only for audit
  (``application_outcome``);
- **not** a confirmation (``outcome-confirmation/1`` refuses the evaluator)
  and **not** a hardware observation. ``hardware_observation`` is always
  ``False``, and a label claiming otherwise is refused;
- **not** a feature. It carries the outcome, its validity and its
  provenance, never the evaluator's measurements, object poses, object
  properties or contact forces. Only the label's ``outcome`` may influence
  a later decision, and only through a separately versioned eligibility
  policy (C11).

Fields:

- ``experience_id`` and ``trial_ref``: the trial it labels (the opaque
  references of the experience store);
- ``trial_record_sha256``: the application record it was joined on (the
  experience's ``provenance.source_sha256``);
- ``evaluation_sha256``: the SHA-256 of the evaluator row's canonical JSON
  (the row itself stays in its own file);
- ``supervisory_outcome``: ``success`` (v2 ``retained``), ``failure`` (v2
  ``lost_*`` or ``excessive_displacement``), or ``None`` when the
  evaluation is invalid (``invalid_evaluation``, ``invalid_placement``):
  **an invalid evaluation is never a label**. ``evaluation_valid`` and
  ``invalid_reason`` say so;
- ``reference_classification``: v2's class name, kept for audit only;
- ``label_source`` (``offline-mujoco-evaluator``), ``criterion_version``
  (the evaluator's rule version, ``evaluator-retention/2``);
- ``generated_at``: wall clock, when the label was made. A label made after
  a decision is never history for it;
- ``provenance``: the labelling configuration's version and SHA-256, the
  collection configuration's SHA-256, the software revision.

``label_id`` is ``sup-`` and the first 32 hex digits of the SHA-256 of the
canonical record without it.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import asdict, dataclass, field
import hashlib
import json
import math

from grasping_control.memory.evidence import OutcomeLabel

LABEL_SCHEMA = 'offline-supervisory-label/1'
LABEL_SOURCE = 'offline-mujoco-evaluator'
CRITERION_VERSIONS = ('evaluator-retention/2',)  # criterion v2 only
SUCCESS_CLASSES = ('retained',)
FAILURE_CLASSES = (
    'lost_during_grasp',
    'lost_during_support_removal',
    'lost_during_load',
    'excessive_displacement',
)
INVALID_CLASSES = ('invalid_evaluation', 'invalid_placement')
# What may describe the label's origin; anything measured stays in the
# evaluator's own file.
PROVENANCE_KEYS = (
    'labelling_config_version',
    'labelling_config_sha256',
    'collection_config_sha256',
    'software_revision',
)


class SupervisionError(ValueError):
    """A supervisory label is malformed or claims more than it is."""


def canonical(value: object) -> str:
    """Return the canonical JSON of ``value``."""
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def sha256_of(value: object) -> str:
    """Return the SHA-256 of ``value``'s canonical JSON."""
    return hashlib.sha256(canonical(value).encode('utf-8')).hexdigest()


def outcome_of(classification: str) -> tuple[OutcomeLabel | None, str]:
    """Return v2 ``classification``'s supervisory outcome, or None and why it is unusable."""
    if classification in SUCCESS_CLASSES:
        return OutcomeLabel.SUCCESS, ''
    if classification in FAILURE_CLASSES:
        return OutcomeLabel.FAILURE, ''
    if classification in INVALID_CLASSES:
        return None, f'invalid evaluation ({classification})'
    return None, f'unknown classification {classification!r}'


@dataclass(frozen=True)
class SupervisoryLabel:
    """One offline, simulation-supervised outcome label of a completed trial."""

    experience_id: str
    trial_ref: str
    trial_record_sha256: str
    evaluation_sha256: str
    application_outcome: str
    supervisory_outcome: OutcomeLabel | None
    reference_classification: str
    evaluation_valid: bool
    invalid_reason: str
    criterion_version: str
    generated_at: float
    provenance: Mapping[str, str] = field(default_factory=dict)
    label_source: str = LABEL_SOURCE
    hardware_observation: bool = False
    schema: str = LABEL_SCHEMA

    def __post_init__(self) -> None:
        """Refuse a label that is not a valid, honest supervisory label."""
        if self.schema != LABEL_SCHEMA:
            raise SupervisionError(f'schema must be {LABEL_SCHEMA}')
        if self.label_source != LABEL_SOURCE:
            raise SupervisionError(f'label source must be {LABEL_SOURCE}')
        if self.hardware_observation:
            raise SupervisionError('a supervisory label is never a hardware observation')
        if not self.experience_id.startswith('exp-') or not self.trial_ref.startswith('trial-'):
            raise SupervisionError('a label names an experience and a trial reference')
        for name in ('trial_record_sha256', 'evaluation_sha256'):
            value = getattr(self, name)
            if len(value) != 64 or any(c not in '0123456789abcdef' for c in value):
                raise SupervisionError(f'{name} must be a SHA-256')
        if self.application_outcome not in {label.value for label in OutcomeLabel}:
            raise SupervisionError(f'unknown application outcome {self.application_outcome!r}')
        if self.criterion_version not in CRITERION_VERSIONS:
            raise SupervisionError(f'criterion {self.criterion_version!r} is not criterion v2')
        if not math.isfinite(self.generated_at) or self.generated_at <= 0:
            raise SupervisionError('generated_at must be a wall-clock time')
        unexpected = set(self.provenance) - set(PROVENANCE_KEYS)
        if unexpected:
            raise SupervisionError(f'provenance may not carry {sorted(unexpected)}')
        expected, reason = outcome_of(self.reference_classification)
        if self.supervisory_outcome is not expected:
            raise SupervisionError(
                f'outcome {self.supervisory_outcome} does not follow from '
                f'{self.reference_classification!r}'
            )
        if self.evaluation_valid != (expected is not None):
            raise SupervisionError('evaluation_valid must match the classification')
        if self.evaluation_valid == bool(self.invalid_reason):
            raise SupervisionError('an invalid evaluation needs a reason, a valid one none')
        if not self.evaluation_valid and self.invalid_reason != reason:
            raise SupervisionError(f'invalid reason must be {reason!r}')

    @property
    def usable(self) -> bool:
        """Return whether the label may supervise anything (a valid evaluation)."""
        return self.evaluation_valid and self.supervisory_outcome is not None

    def body(self) -> dict[str, object]:
        """Return the JSON-compatible record without its id."""
        data = asdict(self)
        data['supervisory_outcome'] = (
            None if self.supervisory_outcome is None else self.supervisory_outcome.value
        )
        data['provenance'] = dict(sorted(self.provenance.items()))
        return data

    @property
    def label_id(self) -> str:
        """Return the label's content-derived identifier."""
        return 'sup-' + sha256_of(self.body())[:32]

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible record with its id."""
        return {'label_id': self.label_id, **self.body()}

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> SupervisoryLabel:
        """Return the label of :meth:`to_dict`; raise SupervisionError if malformed."""
        try:
            outcome = data['supervisory_outcome']
            provenance = data.get('provenance') or {}
            assert isinstance(provenance, Mapping)
            label = cls(
                experience_id=str(data['experience_id']),
                trial_ref=str(data['trial_ref']),
                trial_record_sha256=str(data['trial_record_sha256']),
                evaluation_sha256=str(data['evaluation_sha256']),
                application_outcome=str(data['application_outcome']),
                supervisory_outcome=None if outcome is None else OutcomeLabel(outcome),
                reference_classification=str(data['reference_classification']),
                evaluation_valid=bool(data['evaluation_valid']),
                invalid_reason=str(data['invalid_reason']),
                criterion_version=str(data['criterion_version']),
                generated_at=float(str(data['generated_at'])),
                provenance={str(k): str(v) for k, v in provenance.items()},
                label_source=str(data.get('label_source', '')),
                hardware_observation=bool(data.get('hardware_observation', False)),
                schema=str(data.get('schema', '')),
            )
        except (KeyError, ValueError, TypeError, AssertionError) as error:
            if isinstance(error, SupervisionError):
                raise
            raise SupervisionError(f'malformed supervisory label: {error}') from error
        if 'label_id' in data and data['label_id'] != label.label_id:
            raise SupervisionError('label_id does not match the content')
        return label


@dataclass(frozen=True)
class StoredLabel:
    """A supervisory label as the store holds it."""

    label: SupervisoryLabel
    stored_at: float

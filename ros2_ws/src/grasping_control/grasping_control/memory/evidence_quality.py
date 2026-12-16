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
Historical evidence quality (06B C02), ``memory-evidence-quality/1``.

The frozen simulation-supervised histories were collected as five-effort
sweeps: for each development task (gripper, object, load, repetition) the
collection plan runs the same task at five initial efforts. When a sweep
lost trials (an invalid evaluation, or a trial that was never stored),
the remaining successes are no longer a sweep: their similarity-weighted
medoid moves away from the efforts that are missing, which 06A traced as
the origin of 17 of the 19 Franka effort changes.

Rule ``evidence-quality/1``, generated offline from the collection plan,
the attempt records and the labelling records
(``benchmarks/experience_collection/evidence_quality.py``) into an index
keyed by experience id:

- each planned trial of a sweep has one status: ``success`` or
  ``failure`` (a valid criterion v2 supervisory label of a stored
  experience), ``invalid_evaluation`` (stored, but its evaluation is
  invalid: neither success nor failure), ``not_stored`` (attempted, no
  experience) or ``not_attempted``;
- a sweep is *complete* when every planned effort has a stored
  experience with a valid label (success or failure);
- an experience may **support** a recommendation only if its own label
  is valid **and** its sweep is complete;
- missing trials are never represented: nothing is fabricated for them,
  and they count neither as success nor as failure;
- a valid failure stays comparable negative evidence whatever its sweep
  (it can only make the decision fall back, never steer the medoid);
- an experience absent from the index is not qualified.

Rule ``evidence-quality/2`` (06B step 3) is rule 1 with one more status,
``not_at_target``: a stored, validly labelled trial whose holding effort
never reached its target (the adaptive controller 1.0.0's hold rule was
refused a second step, ``too_soon``; memory-decision-authority-results.md
section 11). Its outcome is not evidence for the tuple it records, so it
is neither success nor failure and its sweep is incomplete. Rule 1
indexes load and behave as before.

The index carries no scenario names: sweeps are opaque digests, so the
runtime decision learns nothing about the scenario beyond the history.
The histories themselves are not changed; the index is versioned and its
SHA-256 is pinned by the eligibility policy that uses it.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

SCHEMA = 'memory-evidence-quality/1'
RULE = 'evidence-quality/1'
RULE_2 = 'evidence-quality/2'  # adds not_at_target
RULES = (RULE, RULE_2)
VALID = ('success', 'failure')
STATUSES = ('success', 'failure', 'invalid_evaluation', 'not_stored', 'not_attempted')
STATUSES_2 = (*STATUSES, 'not_at_target')


class EvidenceQualityError(ValueError):
    """An evidence-quality index that cannot be used."""


@dataclass(frozen=True)
class Sweep:
    """One planned effort sweep (opaque id) and the status of each planned effort."""

    sweep_id: str
    gripper: str
    statuses: Mapping[str, str]  # effort (as written) -> status

    @property
    def complete(self) -> bool:
        """Return whether every planned effort has valid, stored evidence."""
        return bool(self.statuses) and all(s in VALID for s in self.statuses.values())

    def summary(self) -> str:
        """Return the planned and valid counts, for a reason."""
        valid = sum(s in VALID for s in self.statuses.values())
        return f'{valid} of {len(self.statuses)} planned efforts with valid stored evidence'


@dataclass(frozen=True)
class Qualification:
    """Whether one experience may support a recommendation, and why."""

    qualified: bool
    reason: str
    sweep: str | None = None


@dataclass(frozen=True)
class EvidenceQualityIndex:
    """The offline evidence-quality index of one or more frozen histories."""

    rule: str
    experiences: Mapping[str, tuple[str, str]]  # experience id -> (sweep id, status)
    sweeps: Mapping[str, Sweep]
    sha256: str = ''
    source: str = ''
    schema: str = SCHEMA

    def qualify(self, experience_id: str) -> Qualification:
        """Return whether ``experience_id`` may support a recommendation under the rule."""
        entry = self.experiences.get(experience_id)
        if entry is None:
            return Qualification(False, f'not in the evidence-quality index ({self.rule})')
        sweep_id, status = entry
        sweep = self.sweeps[sweep_id]
        if status not in VALID:
            return Qualification(
                False, f'{status.replace("_", " ")}: neither success nor failure', sweep_id
            )
        if not sweep.complete:
            return Qualification(
                False,
                f'incomplete effort sweep ({sweep.summary()}): cannot support ({self.rule})',
                sweep_id,
            )
        return Qualification(True, f'complete effort sweep ({self.rule})', sweep_id)

    def identity(self) -> dict[str, str]:
        """Return what a decision records about the index."""
        return {'schema': self.schema, 'rule': self.rule, 'sha256': self.sha256}


def load_evidence_quality(path: Path, sha256: str | None = None) -> EvidenceQualityIndex:
    """Load and check an index; with ``sha256``, refuse any other content."""
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if sha256 is not None and digest != sha256:
        raise EvidenceQualityError(
            f'{path}: SHA-256 {digest[:12]} is not the pinned {sha256[:12]}'
        )
    data = json.loads(raw)
    if not isinstance(data, dict) or data.get('schema') != SCHEMA:
        raise EvidenceQualityError(f'{path}: schema must be {SCHEMA}')
    rule = data.get('rule')
    if rule not in RULES:
        raise EvidenceQualityError(f'{path}: unknown rule {rule!r}')
    known = STATUSES if rule == RULE else STATUSES_2
    sweeps: dict[str, Sweep] = {}
    for sweep_id, sweep in dict(data.get('sweeps', {})).items():
        statuses = {str(k): str(v) for k, v in dict(sweep['statuses']).items()}
        if not statuses or not set(statuses.values()) <= set(known):
            raise EvidenceQualityError(f'{path}: sweep {sweep_id} has unknown statuses')
        sweeps[str(sweep_id)] = Sweep(str(sweep_id), str(sweep['gripper']), statuses)
    experiences: dict[str, tuple[str, str]] = {}
    for experience_id, entry in dict(data.get('experiences', {})).items():
        sweep_id, status = str(entry['sweep']), str(entry['status'])
        if sweep_id not in sweeps or status not in known:
            raise EvidenceQualityError(f'{path}: experience {experience_id} is inconsistent')
        experiences[str(experience_id)] = (sweep_id, status)
    return EvidenceQualityIndex(str(rule), experiences, sweeps, digest, str(path))

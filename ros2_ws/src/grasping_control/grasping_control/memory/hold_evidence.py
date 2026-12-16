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
Holding-effort evidence quality (06B step 3), ``memory-hold-evidence/1``.

The holding-effort decision (``grasping_control.memory.hold``) rests on
**hold sweeps**: one development context at one initial effort, executed
at the three declared holding efforts (low, baseline, high). Rule
``hold-evidence-quality/1``, generated offline from the frozen histories
(``benchmarks/memory_decision_authority/hold_evidence.py``) into an index
keyed by experience id:

- each level of a sweep has one status: ``success`` or ``failure`` (a
  valid criterion v2 supervisory label of a stored experience that was
  **executed at its target holding effort**), ``not_at_target``,
  ``invalid_evaluation``, ``not_stored`` or ``not_attempted``;
- a sweep is *complete* when every level is success or failure;
- an experience is **hold evidence** only if its own status is valid and
  its sweep is complete; nothing else, in either direction, reaches the
  holding-effort decision (an experience absent from the index never
  does);
- missing levels are never represented: nothing is fabricated.

The index carries no scenario names (sweeps are opaque digests) and names
the frozen histories it was built from by SHA-256 (``sources``): the
decision refuses a history the index does not name. It is versioned and
its SHA-256 is pinned by the eligibility policy that uses it.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

SCHEMA = 'memory-hold-evidence/1'
RULE = 'hold-evidence-quality/1'
VALID = ('success', 'failure')
STATUSES = (
    'success',
    'failure',
    'not_at_target',
    'invalid_evaluation',
    'not_stored',
    'not_attempted',
)


class HoldEvidenceError(ValueError):
    """A holding-effort evidence index that cannot be used."""


@dataclass(frozen=True)
class HoldSweep:
    """One hold sweep (opaque id): its initial effort and each level's status."""

    sweep_id: str
    gripper: str
    initial_effort: float
    levels: Mapping[str, str]  # holding effort (as written) -> status

    @property
    def complete(self) -> bool:
        """Return whether every level has valid evidence executed at its target."""
        return bool(self.levels) and all(s in VALID for s in self.levels.values())


@dataclass(frozen=True)
class HoldEvidence:
    """What the index says about one experience."""

    sweep: HoldSweep
    level: float
    status: str

    @property
    def qualified(self) -> bool:
        """Return whether the experience is hold evidence (valid, complete sweep)."""
        return self.status in VALID and self.sweep.complete


@dataclass(frozen=True)
class HoldEvidenceIndex:
    """The offline holding-effort evidence index of the combined histories."""

    rule: str
    levels: Mapping[str, tuple[float, ...]]  # gripper -> declared levels, ascending
    sources: Mapping[str, frozenset[str]]  # gripper -> SHA-256 of every named history
    sweeps: Mapping[str, HoldSweep]
    experiences: Mapping[str, tuple[str, float, str]]  # id -> (sweep, level, status)
    sha256: str = ''
    source: str = ''
    schema: str = SCHEMA

    def evidence(self, experience_id: str) -> HoldEvidence | None:
        """Return the index entry of ``experience_id`` (None: not hold evidence at all)."""
        entry = self.experiences.get(experience_id)
        if entry is None:
            return None
        sweep_id, level, status = entry
        return HoldEvidence(self.sweeps[sweep_id], level, status)

    def names(self, gripper: str, history_sha256: str) -> bool:
        """Return whether the index was built from the history with ``history_sha256``."""
        return history_sha256 in self.sources.get(gripper, frozenset())

    def identity(self) -> dict[str, str]:
        """Return what a decision records about the index."""
        return {'schema': self.schema, 'rule': self.rule, 'sha256': self.sha256}


def load_hold_evidence(path: Path, sha256: str | None = None) -> HoldEvidenceIndex:
    """Load and check an index; with ``sha256``, refuse any other content."""
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if sha256 is not None and digest != sha256:
        raise HoldEvidenceError(f'{path}: SHA-256 {digest[:12]} is not the pinned {sha256[:12]}')
    data = json.loads(raw)
    if not isinstance(data, dict) or data.get('schema') != SCHEMA:
        raise HoldEvidenceError(f'{path}: schema must be {SCHEMA}')
    if data.get('rule') != RULE:
        raise HoldEvidenceError(f'{path}: unknown rule {data.get("rule")!r}')
    levels: dict[str, tuple[float, ...]] = {}
    for gripper, values in dict(data.get('levels', {})).items():
        ordered = tuple(float(v) for v in values)
        if len(ordered) < 2 or list(ordered) != sorted(set(ordered)):
            raise HoldEvidenceError(f'{path}: {gripper} levels are distinct and ascending')
        levels[str(gripper)] = ordered
    sources = {
        str(gripper): frozenset(
            str(entry['sha256']) for entry in dict(roles).values() if isinstance(entry, Mapping)
        )
        for gripper, roles in dict(data.get('sources', {})).items()
    }
    sweeps: dict[str, HoldSweep] = {}
    for sweep_id, sweep in dict(data.get('sweeps', {})).items():
        gripper = str(sweep['gripper'])
        statuses = {str(k): str(v) for k, v in dict(sweep['levels']).items()}
        if gripper not in levels or not set(statuses.values()) <= set(STATUSES):
            raise HoldEvidenceError(f'{path}: sweep {sweep_id} is inconsistent')
        if {float(k) for k in statuses} != set(levels[gripper]):
            raise HoldEvidenceError(f'{path}: sweep {sweep_id} does not list every level')
        sweeps[str(sweep_id)] = HoldSweep(
            str(sweep_id), gripper, float(sweep['initial_effort']), statuses
        )
    experiences: dict[str, tuple[str, float, str]] = {}
    for experience_id, entry in dict(data.get('experiences', {})).items():
        sweep_id, level, status = str(entry[0]), str(entry[1]), str(entry[2])
        sweep = sweeps.get(sweep_id)
        if sweep is None or sweep.levels.get(level) != status:
            raise HoldEvidenceError(f'{path}: experience {experience_id} is inconsistent')
        experiences[str(experience_id)] = (sweep_id, float(level), status)
    return HoldEvidenceIndex(RULE, levels, sources, sweeps, experiences, digest, str(path))

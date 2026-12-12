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
The experience store interface, independent of any database (C28, C33).

``ExperienceStore`` inserts, retrieves, filters, counts and explicitly
deletes experiences. Implementations: ``sqlite_store.SqliteExperienceStore``
(C29). Nothing is ever deleted implicitly: ``delete`` names the experience
and gives a reason, and the store keeps the deletion's record.

``ExperienceFilter`` (C33) selects by gripper, backend, hardware
configuration, declared object category, available object dimensions,
environment (declared execution), outcome evidence type, observation
validity, software version and schema compatibility. Every criterion is
an exact match; a criterion left as None does not filter.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field
from enum import Enum
from typing import Protocol

from grasping_control.memory.experience import Experience, SCHEMA_VERSION


class StoreError(RuntimeError):
    """The store could not complete an operation (nothing was changed)."""


class DuplicateExperienceError(StoreError):
    """An experience with the same identity is already stored with other content."""


class IntegrityError(StoreError):
    """A stored experience does not match its recorded hash or the schema."""


class InsertStatus(Enum):
    """What an insertion did."""

    INSERTED = 'inserted'
    ALREADY_STORED = 'already_stored'  # the identical experience was stored before


@dataclass(frozen=True)
class ExperienceFilter:
    """Exact-match selection criteria (None: not filtered)."""

    gripper_id: str | None = None
    backend_id: str | None = None
    hardware_config_id: str | None = None
    object_category: str | None = None  # declared category
    required_dimensions: tuple[str, ...] = ()  # object attributes that must be available
    execution: str | None = None  # declared environment execution, e.g. 'simulation'
    evidence_type: str | None = None  # an outcome evidence type the experience must have
    outcome_label: str | None = None  # success, failure or unknown (kept distinct)
    observations_valid: bool | None = None
    software_commit: str | None = None
    schema_version: str | None = field(default=SCHEMA_VERSION)  # compatible schema only
    limit: int | None = None

    def __post_init__(self) -> None:
        """Require a positive limit."""
        if self.limit is not None and self.limit <= 0:
            raise ValueError('limit must be positive')

    def matches(self, experience: Experience) -> bool:
        """Return whether ``experience`` meets every criterion (the reference semantics)."""
        hardware = experience.hardware
        category = experience.object_context.get('category')
        execution = experience.environment_context.get('execution')
        checks = (
            (self.gripper_id, hardware.gripper_id),
            (self.backend_id, hardware.backend_id),
            (self.hardware_config_id, hardware.config_id),
            (self.object_category, category.value if category.available else None),
            (self.execution, execution.value if execution.available else None),
            (self.outcome_label, experience.outcome.label.value),
            (self.observations_valid, experience.measurement_validity.valid),
            (self.software_commit, experience.provenance['software_commit']),
            (self.schema_version, experience.schema_version),
        )
        if any(wanted is not None and wanted != actual for wanted, actual in checks):
            return False
        if self.evidence_type is not None and (
            self.evidence_type not in experience.outcome.evidence_types
        ):
            return False
        available = set(experience.available_dimensions)
        return all(name in available for name in self.required_dimensions)


@dataclass(frozen=True)
class Deletion:
    """The record of an explicit deletion."""

    experience_id: str
    reason: str
    deleted_at: float


class ExperienceStore(Protocol):
    """Persistent experiences: insert, retrieve, filter, count, explicit delete."""

    def insert(self, experience: Experience) -> InsertStatus:
        """
        Store ``experience`` atomically.

        Return ALREADY_STORED for an identical experience; raise
        DuplicateExperienceError for the same identity (experience id or
        trial reference) with other content, and StoreError when nothing
        could be stored.
        """
        ...

    def get(self, experience_id: str) -> Experience | None:
        """Return the stored experience, verified against its hash, or None."""
        ...

    def find(self, selection: ExperienceFilter) -> Sequence[Experience]:
        """Return the matching experiences, oldest first."""
        ...

    def count(self, selection: ExperienceFilter) -> int:
        """Return how many experiences match."""
        ...

    def delete(self, experience_id: str, reason: str) -> bool:
        """Delete one experience explicitly, recording why; return whether it existed."""
        ...

    def deletions(self) -> Sequence[Deletion]:
        """Return the record of explicit deletions."""
        ...

    def close(self) -> None:
        """Release the store's resources."""
        ...

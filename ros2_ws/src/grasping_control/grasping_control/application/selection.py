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
Deterministic profile selection from the declared task context.

The conventional controller's parameters depend only on the gripper, the
backend and the object category the *task declares*: never on simulator
state, object properties it did not declare, earlier trials or outcomes.
``TaskContext`` accepts the declared inputs only, so hidden properties
(pose, the object's name in the scene, its true mass or friction) cannot
reach the selection. A task may declare object attributes
(``declarations.ObjectDeclaration``, with units and sources); they are
recorded with the trial and play no part in the profile selection; so
do the declared environment and expected load (``EnvironmentDeclaration``). The
same inputs always give the same profile.

==========================  ==================================================
Declared category           Profile
==========================  ==================================================
a category of the file      that category's profile
none, or unknown            the fallback category's profile, recorded as a
                            fallback; rejected if the file has no fallback
==========================  ==================================================

A gripper and backend without profiles (the servo backend, an unknown
gripper) is rejected: the baseline does not run there.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field

from grasping_control.application.declarations import (
    EnvironmentDeclaration,
    ObjectDeclaration,
)
from grasping_control.application.profiles import GraspProfile, ProfileSet

TASK_FIELDS = ('trial_id', 'object_category', 'release_after', 'notes', 'object', 'environment')


class ProfileSelectionError(ValueError):
    """No profile applies: the configuration is unsupported."""


@dataclass(frozen=True)
class TaskContext:
    """What the task declares (and nothing else)."""

    trial_id: str
    object_category: str | None = None  # declared by the task, if at all
    release_after: bool = False  # the task requests a release after the grasp
    notes: str = ''
    # What the task declares about the object (05A C01); recorded, never
    # used by the conventional or adaptive selection.
    declared_object: ObjectDeclaration = field(default_factory=ObjectDeclaration)
    # What the task declares about the environment and the load it expects
    # (05A C02); expected conditions, not measurements.
    declared_environment: EnvironmentDeclaration = field(default_factory=EnvironmentDeclaration)

    def __post_init__(self) -> None:
        """Require a trial identifier."""
        if not self.trial_id:
            raise ValueError('a trial_id is required')

    @classmethod
    def from_mapping(cls, data: Mapping[str, object]) -> TaskContext:
        """Build from declared inputs; refuse any other key (no hidden properties)."""
        unknown = set(data) - set(TASK_FIELDS)
        if unknown:
            raise ValueError(
                f'undeclared task inputs {sorted(unknown)}: only {list(TASK_FIELDS)} are accepted'
            )
        category = data.get('object_category')
        if category is not None and not isinstance(category, str):
            raise ValueError('object_category must be a string')
        release = data.get('release_after', False)
        if not isinstance(release, bool):
            raise ValueError('release_after must be true or false')
        declared = data.get('object', {})
        environment = data.get('environment', {})
        if not isinstance(declared, Mapping) or not isinstance(environment, Mapping):
            raise ValueError('object and environment must be mappings of declared attributes')
        return cls(
            str(data.get('trial_id', '')),
            category,
            release,
            str(data.get('notes', '')),
            ObjectDeclaration.from_mapping(declared),
            EnvironmentDeclaration.from_mapping(environment),
        )

    def to_record(self) -> dict[str, object]:
        """Return the context as recorded with the trial."""
        return {
            'trial_id': self.trial_id,
            'object_category': self.object_category,
            'release_after': self.release_after,
            'notes': self.notes,
        }

    def declarations(self) -> dict[str, object]:
        """Return the structured declarations, as recorded with the trial."""
        return {
            'object': self.declared_object.to_record(),
            'environment': self.declared_environment.to_record(),
        }


@dataclass(frozen=True)
class Selection:
    """The selected profile and how it was chosen."""

    profile: GraspProfile
    requested_category: str | None
    fallback: bool
    reason: str
    profiles_version: str
    profiles_sha256: str

    def to_record(self) -> dict[str, object]:
        """Return the selection as recorded with the trial."""
        return {
            'profile_id': self.profile.profile_id,
            'profile_version': self.profile.version,
            'profiles_sha256': self.profiles_sha256,
            'requested_category': self.requested_category,
            'selected_category': self.profile.category,
            'fallback': self.fallback,
            'reason': self.reason,
        }


def select_profile(
    profiles: ProfileSet, gripper: str, backend: str, context: TaskContext
) -> Selection:
    """Return the profile for ``gripper``, ``backend`` and the declared category."""
    available = {c for g, b, c in profiles.profiles if (g, b) == (gripper, backend)}
    if not available:
        configured = sorted({f'{g}/{b}' for g, b, _ in profiles.profiles})
        raise ProfileSelectionError(
            f'no conventional profile for {gripper}/{backend}; configured: {configured}'
        )
    requested = context.object_category
    if requested is not None and requested in available:
        category, fallback, reason = requested, False, f'declared category {requested!r}'
    else:
        why = 'no category declared' if requested is None else f'unknown category {requested!r}'
        if profiles.fallback_category is None:
            raise ProfileSelectionError(f'{why} and no fallback category is defined')
        category, fallback = profiles.fallback_category, True
        reason = f'{why}: fallback {category!r}'
    return Selection(
        profiles.profiles[gripper, backend, category],
        requested,
        fallback,
        reason,
        profiles.version,
        profiles.sha256,
    )

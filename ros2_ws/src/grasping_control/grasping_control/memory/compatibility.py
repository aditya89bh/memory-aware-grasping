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
Hardware compatibility, separate from controller-policy identity (05A C10).

Whether a past trial can inform a present one has two independent parts:

**Physical hardware compatibility** (``HardwareIdentity``): the same
gripper, the same backend, the same native parameter semantics (effort
quantity and unit, speed quantity and unit) and, where the past policy's
decisions depended on sensing, a compatible sensing calibration. Native
values are never converted between grippers or units, so an experience
of another gripper is never compatible: cross-gripper retrieval is
disabled. A sensing calibration is compatible when it is the query's own
or one the rules declare equivalent, and never when the rules list it as
superseded. A conventional trial made no sensing-based decision, so its
calibration ('none') is *not applicable* rather than a mismatch.

**Controller-policy identity** (``PolicyIdentity``): which policy ran the
trial (conventional, adaptive or memory-aware) and where its initial
parameters came from (frozen profile, frozen adaptive configuration or a
memory decision). The policy does not make hardware compatible or
incompatible; the rules state which policies' experiences are accepted
(all by default), and every result reports the policy separately.

Every check is reported with a reason code; the rules are versioned and
recorded with each decision.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

from grasping_control.memory.experience import (
    Experience,
    HardwareConfig,
    POLICIES,
    SCHEMA_VERSION,
)

COMPATIBILITY_VERSION = 'hardware-compatibility/1'
# Policies whose decisions during a trial used the sensing calibration.
SENSING_POLICIES = ('adaptive', 'memory_aware')
NO_CALIBRATION = 'none'


class CompatibilityError(ValueError):
    """Compatibility rules are malformed."""


@dataclass(frozen=True)
class HardwareIdentity:
    """The physical hardware and the semantics of its native parameters."""

    gripper_id: str
    backend_id: str
    effort: tuple[str, str]  # (quantity, unit)
    speed: tuple[str, str]
    sensing_calibration: str

    @classmethod
    def of(cls, hardware: HardwareConfig) -> HardwareIdentity:
        """Return the identity of a hardware configuration."""
        return cls(
            hardware.gripper_id,
            hardware.backend_id,
            (hardware.effort_quantity, hardware.effort_unit),
            (hardware.speed_quantity, hardware.speed_unit),
            hardware.sensing_calibration,
        )

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'gripper_id': self.gripper_id,
            'backend_id': self.backend_id,
            'effort': list(self.effort),
            'speed': list(self.speed),
            'sensing_calibration': self.sensing_calibration,
        }


@dataclass(frozen=True)
class PolicyIdentity:
    """Which controller policy ran a trial and where its parameters came from."""

    policy: str
    parameter_source: str

    @classmethod
    def of(cls, experience: Experience) -> PolicyIdentity:
        """Return the policy identity of a past trial."""
        return cls(experience.execution.policy, experience.parameter_selection.source)

    def to_dict(self) -> dict[str, str]:
        """Return the JSON-compatible form."""
        return {'policy': self.policy, 'parameter_source': self.parameter_source}


@dataclass(frozen=True)
class CompatibilityRules:
    """Which past trials may inform a query (versioned, recorded with decisions)."""

    # Calibrations declared equivalent to a query's calibration (query -> others).
    equivalent_calibrations: Mapping[str, tuple[str, ...]] | None = None
    superseded_calibrations: tuple[str, ...] = ()
    accepted_policies: tuple[str, ...] = POLICIES
    version: str = COMPATIBILITY_VERSION

    def __post_init__(self) -> None:
        """Require known policies and consistent calibration lists."""
        unknown = sorted(set(self.accepted_policies) - set(POLICIES))
        if unknown or not self.accepted_policies:
            raise CompatibilityError(f'accepted policies must be among {POLICIES}: {unknown}')
        equivalent = self.equivalent_calibrations or {}
        for calibration, others in equivalent.items():
            both = set(others) & set(self.superseded_calibrations)
            if calibration in self.superseded_calibrations or both:
                raise CompatibilityError(
                    f'a superseded calibration cannot be equivalent: {sorted(both)}'
                )

    def compatible_calibrations(self, calibration: str) -> tuple[str, ...]:
        """Return the calibrations compatible with ``calibration``."""
        equivalent = (self.equivalent_calibrations or {}).get(calibration, ())
        return (calibration, *equivalent)

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'version': self.version,
            'equivalent_calibrations': {
                k: list(v) for k, v in sorted((self.equivalent_calibrations or {}).items())
            },
            'superseded_calibrations': list(self.superseded_calibrations),
            'accepted_policies': list(self.accepted_policies),
        }


@dataclass(frozen=True)
class CompatibilityCheck:
    """One check's result."""

    name: str  # gripper, backend, effort_units, speed_units, sensing_calibration, ...
    status: str  # pass, fail or not_applicable
    reason: str

    def to_dict(self) -> dict[str, str]:
        """Return the JSON-compatible form."""
        return {'name': self.name, 'status': self.status, 'reason': self.reason}


@dataclass(frozen=True)
class CompatibilityResult:
    """Whether a past trial may inform the query, with every check."""

    hardware: HardwareIdentity
    policy: PolicyIdentity
    checks: tuple[CompatibilityCheck, ...]

    @property
    def compatible(self) -> bool:
        """Return whether no check failed."""
        return all(c.status != 'fail' for c in self.checks)

    @property
    def hardware_compatible(self) -> bool:
        """Return whether the physical hardware checks passed (the policy aside)."""
        return all(c.status != 'fail' for c in self.checks if c.name != 'policy')

    @property
    def reasons(self) -> tuple[str, ...]:
        """Return the reasons of the failed checks."""
        return tuple(c.reason for c in self.checks if c.status == 'fail')

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'compatible': self.compatible,
            'hardware_compatible': self.hardware_compatible,
            'hardware': self.hardware.to_dict(),
            'policy': self.policy.to_dict(),
            'checks': [c.to_dict() for c in self.checks],
        }


def check_compatibility(
    query: HardwareConfig, experience: Experience, rules: CompatibilityRules | None = None
) -> CompatibilityResult:
    """Return whether ``experience`` may inform a decision on ``query``'s hardware."""
    rules = rules or CompatibilityRules()
    want, past = HardwareIdentity.of(query), HardwareIdentity.of(experience.hardware)
    policy = PolicyIdentity.of(experience)
    checks = [
        _equal('gripper', want.gripper_id, past.gripper_id, ' (no cross-gripper transfer)'),
        _equal('backend', want.backend_id, past.backend_id),
        _equal('effort_units', want.effort, past.effort, ' (native units are never converted)'),
        _equal('speed_units', want.speed, past.speed, ' (native units are never converted)'),
        _calibration(want, past, policy, rules),
        _equal('schema', SCHEMA_VERSION, experience.schema_version),
        CompatibilityCheck(
            'policy',
            'pass' if policy.policy in rules.accepted_policies else 'fail',
            f'policy {policy.policy} '
            + ('accepted' if policy.policy in rules.accepted_policies else 'not accepted'),
        ),
    ]
    return CompatibilityResult(past, policy, tuple(checks))


def _equal(name: str, want: object, past: object, note: str = '') -> CompatibilityCheck:
    if want == past:
        return CompatibilityCheck(name, 'pass', f'{name} {past!r} matches')
    return CompatibilityCheck(name, 'fail', f'{name} {past!r} is not {want!r}{note}')


def _calibration(
    want: HardwareIdentity,
    past: HardwareIdentity,
    policy: PolicyIdentity,
    rules: CompatibilityRules,
) -> CompatibilityCheck:
    calibration = past.sensing_calibration
    if calibration in rules.superseded_calibrations:
        return CompatibilityCheck(
            'sensing_calibration', 'fail', f'sensing calibration {calibration} is superseded'
        )
    if policy.policy not in SENSING_POLICIES:
        return CompatibilityCheck(
            'sensing_calibration',
            'not_applicable',
            f'the {policy.policy} policy made no sensing-based decision',
        )
    if calibration in rules.compatible_calibrations(want.sensing_calibration):
        return CompatibilityCheck(
            'sensing_calibration', 'pass', f'sensing calibration {calibration} is compatible'
        )
    return CompatibilityCheck(
        'sensing_calibration',
        'fail',
        f'sensing calibration {calibration} is not compatible with {want.sensing_calibration}',
    )

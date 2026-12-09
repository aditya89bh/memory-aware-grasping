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
Conventional grasp profiles: fixed, versioned baseline parameters.

Loaded from ``config/conventional_profiles.yaml`` (see its header) and
checked when loaded: each profile's open and grasp commands are resolved
with the same ``CapabilityResolver`` the session uses, so a profile the
gripper and backend cannot execute (an unsupported operation or quantity,
a value out of range, a deadline beyond the gateway's) is rejected here,
with the resolver's own errors, before any trial. Physical retries must be
zero. The file's SHA-256 is kept for provenance.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import hashlib
import math
from pathlib import Path

from grasping_control.application.grippers import create_adapter
from grasping_control.application.protocol import OperationRefusedError
from grasping_control.application.records import GraspCommand, NativeParameter, Operation
from grasping_control.application.resolution import CapabilityResolver
from grasping_control.capabilities import CapabilityCatalog
import yaml

SCHEMA = 'conventional-grasp-profiles/1'
STATUSES = ('seed', 'frozen')
RECOVERY_ACTIONS = ('report_unresolved',)
PROFILES_FILE = 'conventional_profiles.yaml'


class ProfileError(ValueError):
    """An invalid profile file or profile."""


@dataclass(frozen=True)
class RetryBudget:
    """How often a step may be repeated."""

    physical: int = 0  # re-grasps: always 0
    transient: int = 0  # re-sends after a transient refusal


@dataclass(frozen=True)
class GraspProfile:
    """The fixed parameters of one gripper, backend and object category."""

    gripper: str
    backend: str
    category: str
    open_aperture_m: float
    close_target_aperture_m: float
    speed: NativeParameter
    effort: NativeParameter
    command_deadline_s: float
    observation_window_s: float
    retries: RetryBudget
    recovery: str
    version: str = ''  # the file's version

    @property
    def profile_id(self) -> str:
        """Return the profile's identifier."""
        return f'{self.gripper}/{self.backend}/{self.category}'

    def command(self, operation: Operation, command_id: str) -> GraspCommand:
        """Return this profile's command for ``operation`` (open, grasp or release)."""
        aperture = {
            Operation.OPEN: self.open_aperture_m,
            Operation.RELEASE: self.open_aperture_m,
            Operation.GRASP: self.close_target_aperture_m,
        }.get(operation)
        if aperture is None:
            raise ProfileError(f'a profile has no {operation.value} command')
        return GraspCommand(
            command_id,
            operation,
            self.gripper,
            self.backend,
            aperture_m=aperture,
            speed=self.speed,
            effort=self.effort,
            timeout_s=self.command_deadline_s,
            profile_id=self.profile_id,
        )


@dataclass(frozen=True)
class ProfileSet:
    """All profiles of one file, with its version and provenance."""

    version: str
    status: str
    fallback_category: str | None
    categories: Mapping[str, str]
    profiles: Mapping[tuple[str, str, str], GraspProfile]
    sha256: str = ''
    source: str = ''
    schema: str = SCHEMA


def load_profiles(
    catalog: CapabilityCatalog, path: Path | None = None, config_dir: Path | None = None
) -> ProfileSet:
    """Load and check the profiles (default: the installed file)."""
    path = path or _default_path()
    raw = path.read_bytes()
    data = yaml.safe_load(raw)
    profiles = parse_profiles(data, catalog, config_dir)
    return ProfileSet(
        profiles.version,
        profiles.status,
        profiles.fallback_category,
        profiles.categories,
        profiles.profiles,
        hashlib.sha256(raw).hexdigest(),
        str(path),
    )


def parse_profiles(
    data: object, catalog: CapabilityCatalog, config_dir: Path | None = None
) -> ProfileSet:
    """Return the checked profiles of ``data`` (a parsed profile file)."""
    if not isinstance(data, dict):
        raise ProfileError('the profile file must be a mapping')
    if data.get('schema') != SCHEMA:
        raise ProfileError(f'schema must be {SCHEMA!r}, not {data.get("schema")!r}')
    version = data.get('version')
    if not isinstance(version, str) or not version:
        raise ProfileError('a version is required')
    status = data.get('status')
    if status not in STATUSES:
        raise ProfileError(f'status must be one of {STATUSES}, not {status!r}')
    categories = data.get('categories')
    if not isinstance(categories, dict) or not categories:
        raise ProfileError('categories must be a non-empty mapping')
    fallback = data.get('fallback_category')
    if fallback is not None and fallback not in categories:
        raise ProfileError(f'fallback category {fallback!r} is not a category')
    entries = data.get('profiles')
    if not isinstance(entries, list) or not entries:
        raise ProfileError('profiles must be a non-empty list')
    profiles: dict[tuple[str, str, str], GraspProfile] = {}
    for index, entry in enumerate(entries):
        profile = _profile(entry, version, f'profile {index}')
        if profile.category not in categories:
            raise ProfileError(f'{profile.profile_id}: unknown category {profile.category!r}')
        key = (profile.gripper, profile.backend, profile.category)
        if key in profiles:
            raise ProfileError(f'{profile.profile_id}: defined twice')
        _check_executable(profile, catalog, config_dir)
        profiles[key] = profile
    if fallback is not None:
        for gripper, backend in {(g, b) for g, b, _ in profiles}:
            if (gripper, backend, fallback) not in profiles:
                raise ProfileError(f'{gripper}/{backend} has no {fallback!r} fallback profile')
    return ProfileSet(
        version, status, fallback, {str(k): str(v) for k, v in categories.items()}, profiles
    )


_FIELDS = {
    'gripper',
    'backend',
    'category',
    'open_aperture_m',
    'close_target_aperture_m',
    'speed',
    'effort',
    'command_deadline_s',
    'observation_window_s',
    'retries',
    'recovery',
}


def _profile(entry: object, version: str, where: str) -> GraspProfile:
    if not isinstance(entry, dict):
        raise ProfileError(f'{where}: must be a mapping')
    missing, unknown = _FIELDS - set(entry), set(entry) - _FIELDS
    if missing or unknown:
        raise ProfileError(f'{where}: missing {sorted(missing)}, unknown {sorted(unknown)}')
    where = f'{entry["gripper"]}/{entry["backend"]}/{entry["category"]}'
    retries = entry['retries']
    if not isinstance(retries, dict) or set(retries) != {'physical', 'transient'}:
        raise ProfileError(f'{where}: retries needs physical and transient')
    physical, transient = retries['physical'], retries['transient']
    if physical != 0:
        raise ProfileError(f'{where}: physical retries must be 0, not {physical!r}')
    if not isinstance(transient, int) or isinstance(transient, bool) or transient < 0:
        raise ProfileError(f'{where}: transient retries must be a non-negative integer')
    if entry['recovery'] not in RECOVERY_ACTIONS:
        raise ProfileError(f'{where}: recovery must be one of {RECOVERY_ACTIONS}')
    window = _number(entry, 'observation_window_s', where)
    if window <= 0.0:
        raise ProfileError(f'{where}: observation_window_s must be positive')
    return GraspProfile(
        str(entry['gripper']),
        str(entry['backend']),
        str(entry['category']),
        _number(entry, 'open_aperture_m', where),
        _number(entry, 'close_target_aperture_m', where),
        _parameter(entry, 'speed', where),
        _parameter(entry, 'effort', where),
        _number(entry, 'command_deadline_s', where),
        window,
        RetryBudget(0, transient),
        str(entry['recovery']),
        version,
    )


def _number(entry: Mapping[str, object], name: str, where: str) -> float:
    value = entry[name]
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value):
        raise ProfileError(f'{where}: {name} must be a finite number, not {value!r}')
    return float(value)


def _parameter(entry: Mapping[str, object], name: str, where: str) -> NativeParameter:
    value = entry[name]
    if not isinstance(value, dict) or set(value) != {'value', 'unit', 'quantity'}:
        raise ProfileError(f'{where}: {name} needs value, unit and quantity')
    try:
        return NativeParameter(_number(value, 'value', where), value['unit'], value['quantity'])
    except ValueError as error:
        raise ProfileError(f'{where}: {name}: {error}') from error


def _check_executable(
    profile: GraspProfile, catalog: CapabilityCatalog, config_dir: Path | None
) -> None:
    """Resolve the profile's commands as the session would; reject if refused."""
    try:
        adapter = create_adapter(catalog, profile.gripper, profile.backend, config_dir)
    except (KeyError, ValueError) as error:
        raise ProfileError(f'{profile.profile_id}: {error}') from error
    resolver = CapabilityResolver(adapter)
    for operation in (Operation.OPEN, Operation.GRASP, Operation.RELEASE):
        try:
            resolver.resolve(profile.command(operation, 'profile-check'))
        except OperationRefusedError as refused:
            raise ProfileError(
                f'{profile.profile_id}: {operation.value} cannot be executed: {refused}'
            ) from refused


def _default_path() -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('grasping_control')) / 'config' / PROFILES_FILE

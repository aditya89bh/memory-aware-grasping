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
Versioned configuration of the adaptive grasp controller (04B C13).

Loaded from ``config/adaptive_controllers.yaml`` (see its header) and
checked when loaded:

- every command the controller can send (open, approach, contact closing,
  release) is resolved with the session's ``CapabilityResolver``, and every
  effort it may set (``effort_range``, ``hold.effort``) with it too, so an
  unexecutable configuration is rejected before any trial;
- the effort range lies within the gateway's, contains the contact and
  hold efforts, and the step and interval are positive;
- the sensing thresholds build the production sensing configurations
  (``ContactConfig``, ``LossConfig``, ``VelocityConfig``: 50-100 Hz);
- recovery is ``report_unresolved`` (no release or re-grasp of its own).

Schema 2 (06B follow-up) adds one required key per controller,
``adjustment_interval_from``: what ``min_interval_s`` is timed from. ``sent``
(the only behaviour of schema 1, which may not state it) times it from when
the controller sent the previous adjustment; ``applied`` from when it saw the
gateway's answer that the previous adjustment was applied. The gateway times
its own minimum interval from when it applied the previous adjustment, so
under ``sent`` a second step can reach it too soon and be refused
(``too_soon``); under ``applied`` it cannot, because the answer is seen only
after the gateway applied the adjustment. Schema 1 files load unchanged.

The file's SHA-256 is kept for provenance.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, replace
import hashlib
import math
from pathlib import Path

from grasping_control.application.grippers import create_adapter
from grasping_control.application.protocol import OperationRefusedError
from grasping_control.application.records import GraspCommand, NativeParameter, Operation
from grasping_control.application.resolution import CapabilityResolver
from grasping_control.capabilities import CapabilityCatalog
from grasping_control.sensing.contact import ContactConfig
from grasping_control.sensing.retention import LossConfig
from grasping_control.sensing.velocity import VelocityConfig
import yaml

SCHEMA = 'adaptive-grasp-config/1'
SCHEMA_2 = 'adaptive-grasp-config/2'
SCHEMAS = (SCHEMA, SCHEMA_2)
INTERVAL_SENT = 'sent'  # min_interval_s from the previous adjustment's request (schema 1)
INTERVAL_APPLIED = 'applied'  # from the answer that the previous one was applied
INTERVAL_FROM = (INTERVAL_SENT, INTERVAL_APPLIED)
STATUSES = ('seed', 'frozen')
RECOVERY_ACTIONS = ('report_unresolved',)
CONFIG_FILE = 'adaptive_controllers.yaml'
DEFAULT_CATEGORY = 'default'


class AdaptiveConfigError(ValueError):
    """An invalid adaptive configuration."""


@dataclass(frozen=True)
class AdaptiveParameters:
    """The adaptive controller's parameters for one gripper and backend."""

    gripper: str
    backend: str
    open_aperture_m: Mapping[str, float]  # per declared category ('default' required)
    close_target_aperture_m: float
    approach_speed: NativeParameter
    approach_until_margin_m: float | None
    contact_speed: NativeParameter
    contact_effort: NativeParameter
    hold_effort: NativeParameter
    effort_min: float
    effort_max: float
    max_step: float
    min_interval_s: float
    max_adjustments: int
    adjustment_deadline_s: float
    contact: ContactConfig
    loss: LossConfig
    velocity: VelocityConfig
    period_s: float
    settle_s: float
    window_s: float
    max_invalid_observations: int
    execution_deadline_s: float
    max_duration_s: float
    recovery: str
    interval_from: str = INTERVAL_SENT  # what min_interval_s is timed from

    @property
    def controller_id(self) -> str:
        """Return the controller's identifier."""
        return f'{self.gripper}/{self.backend}'

    def open_aperture(self, category: str | None) -> float:
        """Return the opening for a declared ``category`` (else the default)."""
        return self.open_aperture_m.get(category or '', self.open_aperture_m[DEFAULT_CATEGORY])

    def effort(self, value: float) -> NativeParameter:
        """Return ``value`` as this gripper's native effort parameter."""
        return replace(self.contact_effort, value=value)

    def command(
        self,
        operation: Operation,
        command_id: str,
        aperture_m: float,
        speed: NativeParameter | None = None,
    ) -> GraspCommand:
        """Return a command at ``aperture_m``; closing at ``speed`` (else contact speed)."""
        return GraspCommand(
            command_id,
            operation,
            self.gripper,
            self.backend,
            aperture_m=aperture_m,
            speed=speed or self.contact_speed,
            effort=self.contact_effort,
            timeout_s=self.execution_deadline_s,
            profile_id=f'adaptive:{self.controller_id}',
        )


@dataclass(frozen=True)
class AdaptiveConfig:
    """All adaptive controllers of one file, with its version and provenance."""

    version: str
    status: str
    sensing_calibration: str
    base_profiles: str
    category_widths_m: Mapping[str, float]
    controllers: Mapping[tuple[str, str], AdaptiveParameters]
    sha256: str = ''
    source: str = ''
    schema: str = SCHEMA

    def parameters(self, gripper: str, backend: str) -> AdaptiveParameters:
        """Return the controller of ``gripper`` and ``backend`` (KeyError if none)."""
        try:
            return self.controllers[gripper, backend]
        except KeyError:
            raise KeyError(f'no adaptive controller for {gripper}/{backend}') from None


def load_adaptive_config(
    catalog: CapabilityCatalog, path: Path | None = None, config_dir: Path | None = None
) -> AdaptiveConfig:
    """Load and check the configuration (default: the installed file)."""
    path = path or _default_path()
    raw = path.read_bytes()
    config = parse_adaptive_config(yaml.safe_load(raw), catalog, config_dir)
    return replace(config, sha256=hashlib.sha256(raw).hexdigest(), source=str(path))


def parse_adaptive_config(
    data: object, catalog: CapabilityCatalog, config_dir: Path | None = None
) -> AdaptiveConfig:
    """Return the checked configuration of ``data`` (a parsed file)."""
    if not isinstance(data, dict):
        raise AdaptiveConfigError('the configuration must be a mapping')
    schema = data.get('schema')
    if schema not in SCHEMAS:
        raise AdaptiveConfigError(f'schema must be one of {SCHEMAS}, not {schema!r}')
    for name in ('version', 'sensing_calibration', 'base_profiles'):
        if not isinstance(data.get(name), str) or not data[name]:
            raise AdaptiveConfigError(f'{name} is required')
    if data.get('status') not in STATUSES:
        raise AdaptiveConfigError(f'status must be one of {STATUSES}')
    widths = data.get('category_widths_m')
    if not isinstance(widths, dict) or not widths:
        raise AdaptiveConfigError('category_widths_m must be a non-empty mapping')
    category_widths = {str(k): _positive(widths, k, 'category_widths_m') for k in widths}
    entries = data.get('controllers')
    if not isinstance(entries, list) or not entries:
        raise AdaptiveConfigError('controllers must be a non-empty list')
    controllers: dict[tuple[str, str], AdaptiveParameters] = {}
    for index, entry in enumerate(entries):
        parameters = _parameters(entry, f'controller {index}', str(schema))
        key = (parameters.gripper, parameters.backend)
        if key in controllers:
            raise AdaptiveConfigError(f'{parameters.controller_id}: defined twice')
        _check_executable(parameters, catalog, config_dir, category_widths)
        controllers[key] = parameters
    return AdaptiveConfig(
        str(data['version']),
        str(data['status']),
        str(data['sensing_calibration']),
        str(data['base_profiles']),
        category_widths,
        controllers,
        schema=str(schema),
    )


_FIELDS = {
    'gripper',
    'backend',
    'open_aperture_m',
    'close_target_aperture_m',
    'approach',
    'contact',
    'hold',
    'effort_range',
    'max_step',
    'min_interval_s',
    'max_adjustments',
    'adjustment_deadline_s',
    'contact_detection',
    'loss',
    'observation',
    'max_invalid_observations',
    'execution_deadline_s',
    'max_duration_s',
    'recovery',
}
_DETECTION = {
    'stall_window_s',
    'stall_motion_tolerance',
    'target_tolerance',
    'velocity_drop_fraction',
    'velocity_confirm_samples',
}


def _parameters(entry: object, where: str, schema: str = SCHEMA) -> AdaptiveParameters:
    if not isinstance(entry, dict):
        raise AdaptiveConfigError(f'{where}: must be a mapping')
    entry = dict(entry)
    fields = _FIELDS | {'adjustment_interval_from'} if schema == SCHEMA_2 else _FIELDS
    missing, unknown = fields - set(entry), set(entry) - fields
    if missing or unknown:
        raise AdaptiveConfigError(f'{where}: missing {sorted(missing)}, unknown {sorted(unknown)}')
    where = f'{entry["gripper"]}/{entry["backend"]}'
    contact = _mapping(entry, 'contact', where)
    if set(contact) != {'speed', 'effort'}:
        raise AdaptiveConfigError(f'{where}: contact needs speed and effort')
    detection = _mapping(entry, 'contact_detection', where)
    if set(detection) != _DETECTION:
        raise AdaptiveConfigError(f'{where}: contact_detection needs {sorted(_DETECTION)}')
    approach = _mapping(entry, 'approach', where)
    if set(approach) != {'speed', 'until_margin_m'}:
        raise AdaptiveConfigError(f'{where}: approach needs speed and until_margin_m')
    margin = approach['until_margin_m']
    if margin is not None:
        margin = _positive(approach, 'until_margin_m', where)
    hold = _mapping(entry, 'hold', where)
    effort_range = _mapping(entry, 'effort_range', where)
    observation = _mapping(entry, 'observation', where)
    loss = _mapping(entry, 'loss', where)
    apertures = _mapping(entry, 'open_aperture_m', where)
    if DEFAULT_CATEGORY not in apertures:
        raise AdaptiveConfigError(f'{where}: open_aperture_m needs a {DEFAULT_CATEGORY!r} entry')
    if entry['recovery'] not in RECOVERY_ACTIONS:
        raise AdaptiveConfigError(f'{where}: recovery must be one of {RECOVERY_ACTIONS}')
    interval_from = entry.get('adjustment_interval_from', INTERVAL_SENT)
    if interval_from not in INTERVAL_FROM:
        raise AdaptiveConfigError(
            f'{where}: adjustment_interval_from must be one of {INTERVAL_FROM}'
        )
    try:
        period = _positive(observation, 'period_s', where)
        contact_config = ContactConfig(
            _positive(detection, 'stall_motion_tolerance', where),
            _positive(detection, 'target_tolerance', where),
            _positive(detection, 'stall_window_s', where),
            _positive(detection, 'velocity_drop_fraction', where),
            _count(detection, 'velocity_confirm_samples', where),
        )
        loss_config = LossConfig(
            _positive(loss, 'loss_motion', where),
            _positive(loss, 'loss_velocity', where),
            _count(loss, 'velocity_confirm_samples', where),
        )
        velocity = VelocityConfig(rate_hz=1.0 / period)
    except ValueError as error:
        raise AdaptiveConfigError(f'{where}: {error}') from error
    parameters = AdaptiveParameters(
        str(entry['gripper']),
        str(entry['backend']),
        {str(k): _positive(apertures, k, where) for k in apertures},
        _number(entry, 'close_target_aperture_m', where),
        _parameter(approach, 'speed', where),
        margin,
        _parameter(contact, 'speed', where),
        _parameter(contact, 'effort', where),
        _parameter(hold, 'effort', where),
        _positive(effort_range, 'min', where),
        _positive(effort_range, 'max', where),
        _positive(entry, 'max_step', where),
        _positive(entry, 'min_interval_s', where),
        _count(entry, 'max_adjustments', where, minimum=0),
        _positive(entry, 'adjustment_deadline_s', where),
        contact_config,
        loss_config,
        velocity,
        period,
        _positive(observation, 'settle_s', where),
        _positive(observation, 'window_s', where),
        _count(entry, 'max_invalid_observations', where),
        _positive(entry, 'execution_deadline_s', where),
        _positive(entry, 'max_duration_s', where),
        str(entry['recovery']),
        str(interval_from),
    )
    if set(hold) != {'effort'} or set(effort_range) != {'min', 'max'}:
        raise AdaptiveConfigError(f'{where}: hold needs effort; effort_range min and max')
    if set(observation) != {'period_s', 'settle_s', 'window_s'}:
        raise AdaptiveConfigError(f'{where}: observation needs period_s, settle_s, window_s')
    _check_efforts(parameters, where)
    return parameters


def _check_efforts(parameters: AdaptiveParameters, where: str) -> None:
    low, high = parameters.effort_min, parameters.effort_max
    if low >= high:
        raise AdaptiveConfigError(f'{where}: effort_range min must be below max')
    for name in ('contact_effort', 'hold_effort'):
        effort: NativeParameter = getattr(parameters, name)
        if (effort.unit, effort.quantity) != (
            parameters.contact_effort.unit,
            parameters.contact_effort.quantity,
        ):
            raise AdaptiveConfigError(f'{where}: {name} is not the contact effort quantity')
        if not low <= effort.value <= high:
            raise AdaptiveConfigError(f'{where}: {name} {effort.value} is outside [{low}, {high}]')
    if parameters.max_step > high - low:
        raise AdaptiveConfigError(f'{where}: max_step exceeds the effort range')
    if parameters.approach_speed.quantity != parameters.contact_speed.quantity:
        raise AdaptiveConfigError(f'{where}: approach and contact speeds differ in quantity')


def _check_executable(
    parameters: AdaptiveParameters,
    catalog: CapabilityCatalog,
    config_dir: Path | None,
    widths: Mapping[str, float],
) -> None:
    """Resolve every command and effort the controller can send; reject if refused."""
    where = parameters.controller_id
    try:
        adapter = create_adapter(catalog, parameters.gripper, parameters.backend, config_dir)
    except (KeyError, ValueError) as error:
        raise AdaptiveConfigError(f'{where}: {error}') from error
    resolver = CapabilityResolver(adapter)
    commands = [
        parameters.command(Operation.OPEN, 'check', aperture)
        for aperture in parameters.open_aperture_m.values()
    ]
    commands.append(
        parameters.command(Operation.GRASP, 'check', parameters.close_target_aperture_m)
    )
    if parameters.approach_until_margin_m is not None:
        # As the controller plans it: an approach only where it ends short of
        # the category's opening (otherwise one closing at contact speed).
        for category, width in widths.items():
            if width + parameters.approach_until_margin_m >= parameters.open_aperture(category):
                continue
            commands.append(
                parameters.command(
                    Operation.MOVE,
                    'check',
                    width + parameters.approach_until_margin_m,
                    parameters.approach_speed,
                )
            )
    for value in (parameters.effort_min, parameters.effort_max, parameters.hold_effort.value):
        commands.append(
            replace(
                parameters.command(Operation.GRASP, 'check', parameters.close_target_aperture_m),
                effort=parameters.effort(value),
            )
        )
    for command in commands:
        try:
            resolver.resolve(command)
        except OperationRefusedError as refused:
            raise AdaptiveConfigError(
                f'{where}: {command.operation.value} at {command.aperture_m} m cannot be '
                f'executed: {refused}'
            ) from refused


def _mapping(entry: Mapping[str, object], name: str, where: str) -> dict[str, object]:
    value = entry.get(name)
    if not isinstance(value, dict):
        raise AdaptiveConfigError(f'{where}: {name} must be a mapping')
    return {str(k): v for k, v in value.items()}


def _number(entry: Mapping[str, object], name: str, where: str) -> float:
    value = entry.get(name)
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value):
        raise AdaptiveConfigError(f'{where}: {name} must be a finite number, not {value!r}')
    return float(value)


def _positive(entry: Mapping[str, object], name: str, where: str) -> float:
    value = _number(entry, name, where)
    if value <= 0.0:
        raise AdaptiveConfigError(f'{where}: {name} must be positive')
    return value


def _count(entry: Mapping[str, object], name: str, where: str, minimum: int = 1) -> int:
    value = entry.get(name)
    if not isinstance(value, int) or isinstance(value, bool) or value < minimum:
        raise AdaptiveConfigError(f'{where}: {name} must be an integer of at least {minimum}')
    return value


def _parameter(entry: Mapping[str, object], name: str, where: str) -> NativeParameter:
    value = entry.get(name)
    if not isinstance(value, dict) or set(value) != {'value', 'unit', 'quantity'}:
        raise AdaptiveConfigError(f'{where}: {name} needs value, unit and quantity')
    try:
        return NativeParameter(_number(value, 'value', where), value['unit'], value['quantity'])
    except ValueError as error:
        raise AdaptiveConfigError(f'{where}: {name}: {error}') from error


def _default_path() -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('grasping_control')) / 'config' / CONFIG_FILE

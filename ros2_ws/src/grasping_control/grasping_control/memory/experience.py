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
The versioned experience schema (C24).

One ``Experience`` per finished trial, schema ``grasp-experience/2``:

- identity: ``experience_id`` (derived from the source record's hash, so
  the same trial record always yields the same id), ``trial_ref`` (an
  opaque reference derived from the application's trial id; the readable
  trial id is kept only in the source record, because a harness may name
  trials after evaluation scenarios; with the start stamps it names one
  execution), ``recorded_at`` (wall clock, s);
- hardware: gripper, backend and their native parameter semantics (effort
  quantity and unit, speed quantity and unit) and sensing calibration;
- ``object_context`` and ``environment_context`` (``context``): declared,
  measured, estimated or unavailable;
- ``initial_parameters`` and ``final_parameters`` (native units; the
  target holding effort where the policy has one);
- ``parameter_selection``: where the initial parameters came from (the
  frozen profile, the frozen adaptive configuration or a recorded memory
  decision);
- ``observations``: a summary of what the application observed;
- ``adaptive_actions``: every change the policy made (or decided not to);
- ``execution``: how each command ended and how the policy terminated,
  its duration and its wall-clock start and finish;
- ``outcome``: the application's outcome label with its evidence and
  reliability (``evidence``); ``measurement_validity``;
- ``provenance``: software and configuration versions, the source
  record's schema and hash and the experience's schema lineage.

An experience is data about the past. It is not read by any controller.

**Schema evolution (05A C03).** ``grasp-experience/2`` adds the declared
object and environment attributes (``context``), the target holding effort,
the execution start and finish times, the parameter source and the schema
lineage, and accepts the ``memory_aware`` policy. ``upgrade_v1`` rewrites a
stored ``grasp-experience/1`` payload explicitly: every attribute or field
that version 1 did not record is unavailable or None, never inferred; the
version-1 ``external_load`` (never recorded as available) has no version-2
counterpart and an available one is refused, not guessed into the expected
or measured load. The identity (experience id, trial reference) is kept and
the lineage names both schemas.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import hashlib
import json
import math

from grasping_control.memory.context import (
    context_from_dict,
    ContextError,
    ContextModel,
    ENVIRONMENT_ATTRIBUTES,
    ENVIRONMENT_ATTRIBUTES_V1,
    OBJECT_ATTRIBUTES,
    OBJECT_ATTRIBUTES_V1,
)
from grasping_control.memory.evidence import (
    EvidenceError,
    MeasurementValidity,
    OutcomeEvidence,
)

SCHEMA_VERSION = 'grasp-experience/2'
SCHEMA_VERSION_V1 = 'grasp-experience/1'
POLICIES = ('conventional', 'adaptive', 'memory_aware')
# Where a trial's initial parameters came from.
PARAMETER_SOURCES = ('frozen_profile', 'adaptive_frozen', 'memory')
NOT_IN_V1 = 'not recorded in grasp-experience/1'


class ExperienceError(ValueError):
    """An experience is incomplete, malformed or contradicts itself."""


class IncompatibleSchemaError(ExperienceError):
    """An experience (or store) uses a schema version this code does not read."""


def _finite(value: float | None, name: str) -> None:
    if value is not None and not math.isfinite(value):
        raise ExperienceError(f'{name} must be finite')


@dataclass(frozen=True)
class HardwareConfig:
    """The gripper, backend and the semantics of their native parameters."""

    gripper_id: str
    backend_id: str
    effort_quantity: str  # e.g. actuator_tendon_force_limit
    effort_unit: str  # e.g. N
    speed_quantity: str
    speed_unit: str
    sensing_calibration: str

    def __post_init__(self) -> None:
        """Require every field."""
        for name, value in self.to_dict().items():
            if not value:
                raise ExperienceError(f'hardware {name} is required')

    @property
    def config_id(self) -> str:
        """Return a stable identifier of the configuration."""
        return (
            f'{self.gripper_id}/{self.backend_id}/{self.effort_quantity}[{self.effort_unit}]/'
            f'{self.speed_quantity}[{self.speed_unit}]/{self.sensing_calibration}'
        )

    def to_dict(self) -> dict[str, str]:
        """Return the JSON-compatible form."""
        return {
            'gripper_id': self.gripper_id,
            'backend_id': self.backend_id,
            'effort_quantity': self.effort_quantity,
            'effort_unit': self.effort_unit,
            'speed_quantity': self.speed_quantity,
            'speed_unit': self.speed_unit,
            'sensing_calibration': self.sensing_calibration,
        }


@dataclass(frozen=True)
class ParameterSet:
    """Grasp parameters in the hardware configuration's native units."""

    open_aperture_m: float | None
    approach_speed: float | None
    approach_until_margin_m: float | None
    contact_speed: float | None
    effort: float | None  # None: the limit is not known (an unanswered adjustment)
    # The target holding effort (same unit as effort); None: not recorded.
    hold_effort: float | None = None

    def __post_init__(self) -> None:
        """Require finite values."""
        for name, value in self.to_dict().items():
            _finite(value, name)

    def to_dict(self) -> dict[str, float | None]:
        """Return the JSON-compatible form."""
        return {
            'open_aperture_m': self.open_aperture_m,
            'approach_speed': self.approach_speed,
            'approach_until_margin_m': self.approach_until_margin_m,
            'contact_speed': self.contact_speed,
            'effort': self.effort,
            'hold_effort': self.hold_effort,
        }


@dataclass(frozen=True)
class ParameterSelection:
    """Where a trial's initial parameters came from."""

    source: str  # one of PARAMETER_SOURCES
    decision_ref: str | None = None  # the memory decision's reference (source 'memory')

    def __post_init__(self) -> None:
        """Require a known source; a decision reference exactly for memory."""
        if self.source not in PARAMETER_SOURCES:
            raise ExperienceError(f'unknown parameter source {self.source!r}')
        if (self.source == 'memory') != bool(self.decision_ref):
            raise ExperienceError('a decision reference exactly for memory-selected parameters')

    def to_dict(self) -> dict[str, str | None]:
        """Return the JSON-compatible form."""
        return {'source': self.source, 'decision_ref': self.decision_ref}


ACTION_KINDS = ('effort_adjustment', 'retain')
ACTION_STATUSES = ('applied', 'refused', 'deadline_expired', 'late', 'not_sent')


@dataclass(frozen=True)
class AdaptiveAction:
    """One change the policy made, or its decision to keep a parameter."""

    kind: str
    parameter: str  # e.g. 'effort'
    from_value: float | None
    to_value: float | None
    status: str
    reason: str
    stamp: float | None = None  # observation time (simulation clock) it was based on

    def __post_init__(self) -> None:
        """Require a known kind, status and a reason."""
        if self.kind not in ACTION_KINDS:
            raise ExperienceError(f'unknown action kind {self.kind!r}')
        if self.status not in ACTION_STATUSES:
            raise ExperienceError(f'unknown action status {self.status!r}')
        if not self.reason:
            raise ExperienceError('an action needs a reason')
        _finite(self.from_value, 'from_value')
        _finite(self.to_value, 'to_value')

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'kind': self.kind,
            'parameter': self.parameter,
            'from_value': self.from_value,
            'to_value': self.to_value,
            'status': self.status,
            'reason': self.reason,
            'stamp': self.stamp,
        }


@dataclass(frozen=True)
class ObservationSummary:
    """What the application observed during the trial (its own sensing only)."""

    samples: int
    # None: not assessed by the policy (the conventional controller detects
    # neither contact nor loss), which is not the same as False.
    contact_detected: bool | None
    contact_detector: str  # e.g. 'stall', 'velocity_drop' ('' without contact)
    settled: bool | None
    loss_indicated: bool | None  # a potential loss in the finger positions (indirect)
    window_s: float | None  # observation window after the grasp

    def __post_init__(self) -> None:
        """Require consistent values."""
        if self.samples < 0:
            raise ExperienceError('samples is not negative')
        if self.contact_detector and self.contact_detected is not True:
            raise ExperienceError('a contact detector without a contact')
        _finite(self.window_s, 'window_s')

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'samples': self.samples,
            'contact_detected': self.contact_detected,
            'contact_detector': self.contact_detector,
            'settled': self.settled,
            'loss_indicated': self.loss_indicated,
            'window_s': self.window_s,
        }


@dataclass(frozen=True)
class CommandStatus:
    """How one command ended (execution status, never an outcome)."""

    operation: str
    status: str

    def to_dict(self) -> dict[str, str]:
        """Return the JSON-compatible form."""
        return {'operation': self.operation, 'status': self.status}


@dataclass(frozen=True)
class ExecutionSummary:
    """The commands' results and the policy's termination."""

    policy: str
    commands: tuple[CommandStatus, ...]
    termination: str | None  # the adaptive policy's termination
    final_state: str | None
    duration_s: float
    errors: int
    # Wall clock (s since the epoch) at the trial's start and finish; None
    # where not recorded (grasp-experience/1 recorded neither).
    started_at: float | None = None
    finished_at: float | None = None

    def __post_init__(self) -> None:
        """Require a known policy, a finite duration and ordered times."""
        if self.policy not in POLICIES:
            raise ExperienceError(f'unknown policy {self.policy!r}')
        _finite(self.duration_s, 'duration_s')
        _finite(self.started_at, 'started_at')
        _finite(self.finished_at, 'finished_at')
        if self.duration_s < 0 or self.errors < 0:
            raise ExperienceError('duration and errors are not negative')
        if (
            self.started_at is not None
            and self.finished_at is not None
            and self.finished_at < self.started_at
        ):
            raise ExperienceError('a trial finishes after it starts')

    @property
    def status(self) -> str:
        """Return 'succeeded' when every command did, else the first other status."""
        for command in self.commands:
            if command.status != 'succeeded':
                return command.status
        return 'succeeded'

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'policy': self.policy,
            'commands': [c.to_dict() for c in self.commands],
            'termination': self.termination,
            'final_state': self.final_state,
            'duration_s': self.duration_s,
            'errors': self.errors,
            'started_at': self.started_at,
            'finished_at': self.finished_at,
            'status': self.status,
        }


PROVENANCE_FIELDS = (
    'software_commit',
    'python',
    'ros_distro',
    'policy_config_schema',
    'policy_config_version',
    'policy_config_status',
    'policy_config_sha256',
    'classifier_rule_version',
    'source_schema',
    'source_sha256',
    'converter',
    'schema_lineage',  # the experience schemas it was written in, oldest first
)


@dataclass(frozen=True)
class Provenance:
    """Software, configuration and source record of an experience."""

    values: Mapping[str, str]

    def __post_init__(self) -> None:
        """Require exactly the provenance fields; 'unknown' where not known."""
        if set(self.values) != set(PROVENANCE_FIELDS):
            raise ExperienceError(
                f'provenance fields {sorted(self.values)} are not {sorted(PROVENANCE_FIELDS)}'
            )
        if not self.values['source_sha256'] or not self.values['converter']:
            raise ExperienceError('provenance needs the source hash and the converter')
        if not self.values['schema_lineage'].endswith(SCHEMA_VERSION):
            raise ExperienceError(f'the schema lineage ends with {SCHEMA_VERSION!r}')

    def __getitem__(self, name: str) -> str:
        """Return field ``name``."""
        return self.values[name]

    def to_dict(self) -> dict[str, str]:
        """Return the JSON-compatible form."""
        return {name: self.values[name] for name in PROVENANCE_FIELDS}


@dataclass(frozen=True)
class Experience:
    """One finished trial as the application knew it."""

    experience_id: str
    trial_ref: str
    recorded_at: float  # wall clock (s since the epoch) when the trial started
    hardware: HardwareConfig
    object_context: ContextModel
    environment_context: ContextModel
    initial_parameters: ParameterSet
    observations: ObservationSummary
    adaptive_actions: tuple[AdaptiveAction, ...]
    final_parameters: ParameterSet
    parameter_selection: ParameterSelection
    execution: ExecutionSummary
    outcome: OutcomeEvidence
    measurement_validity: MeasurementValidity
    provenance: Provenance
    schema_version: str = SCHEMA_VERSION

    def __post_init__(self) -> None:
        """Check the schema version, identity and contexts."""
        if self.schema_version != SCHEMA_VERSION:
            raise IncompatibleSchemaError(
                f'experience schema {self.schema_version!r} is not {SCHEMA_VERSION!r}'
            )
        if not self.experience_id.startswith('exp-') or not self.trial_ref.startswith('trial-'):
            raise ExperienceError('experience_id and trial_ref have the exp-/trial- forms')
        _finite(self.recorded_at, 'recorded_at')
        if self.object_context.names != OBJECT_ATTRIBUTES:
            raise ExperienceError('the object context has the object attributes')
        if self.environment_context.names != ENVIRONMENT_ATTRIBUTES:
            raise ExperienceError('the environment context has the environment attributes')
        if self.execution.policy == 'conventional' and self.adaptive_actions:
            raise ExperienceError('a conventional trial has no adaptive actions')
        expected = {
            'conventional': ('frozen_profile',),
            'adaptive': ('adaptive_frozen',),
            'memory_aware': ('adaptive_frozen', 'memory'),
        }[self.execution.policy]
        if self.parameter_selection.source not in expected:
            raise ExperienceError(
                f'a {self.execution.policy} trial takes its parameters from {expected}'
            )
        started = self.execution.started_at
        if started is not None and started != self.recorded_at:
            raise ExperienceError('recorded_at is the execution start')

    @property
    def available_dimensions(self) -> tuple[str, ...]:
        """Return the known object attributes."""
        return self.object_context.available()

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form (the stored payload)."""
        return {
            'schema_version': self.schema_version,
            'experience_id': self.experience_id,
            'trial_ref': self.trial_ref,
            'recorded_at': self.recorded_at,
            'hardware': self.hardware.to_dict(),
            'object_context': self.object_context.to_dict(),
            'environment_context': self.environment_context.to_dict(),
            'initial_parameters': self.initial_parameters.to_dict(),
            'observations': self.observations.to_dict(),
            'adaptive_actions': [a.to_dict() for a in self.adaptive_actions],
            'final_parameters': self.final_parameters.to_dict(),
            'parameter_selection': self.parameter_selection.to_dict(),
            'execution': self.execution.to_dict(),
            'outcome': self.outcome.to_dict(),
            'measurement_validity': self.measurement_validity.to_dict(),
            'provenance': self.provenance.to_dict(),
        }

    def canonical_json(self) -> str:
        """Return the payload as canonical JSON (sorted keys, no spaces)."""
        return canonical_json(self.to_dict())

    def content_sha256(self) -> str:
        """Return the SHA-256 of the canonical payload."""
        return hashlib.sha256(self.canonical_json().encode('utf-8')).hexdigest()


def canonical_json(data: object) -> str:
    """Return ``data`` as canonical JSON (sorted keys, compact, finite numbers only)."""
    return json.dumps(data, sort_keys=True, separators=(',', ':'), allow_nan=False)


EXPERIENCE_FIELDS = (
    'schema_version',
    'experience_id',
    'trial_ref',
    'recorded_at',
    'hardware',
    'object_context',
    'environment_context',
    'initial_parameters',
    'observations',
    'adaptive_actions',
    'final_parameters',
    'parameter_selection',
    'execution',
    'outcome',
    'measurement_validity',
    'provenance',
)


def experience_from_dict(data: Mapping[str, object]) -> Experience:
    """
    Return the experience of a stored payload.

    Raise IncompatibleSchemaError for another schema version and
    ExperienceError for a malformed or incomplete payload (missing fields
    are never filled with defaults).
    """
    if not isinstance(data, Mapping):
        raise ExperienceError('an experience is a mapping')
    version = data.get('schema_version')
    if version != SCHEMA_VERSION:
        raise IncompatibleSchemaError(f'experience schema {version!r} is not {SCHEMA_VERSION!r}')
    missing = sorted(set(EXPERIENCE_FIELDS) - set(data))
    extra = sorted(set(data) - set(EXPERIENCE_FIELDS))
    if missing or extra:
        raise ExperienceError(f'experience fields missing {missing}, unexpected {extra}')
    try:
        execution = dict(_mapping(data['execution']))
        execution.pop('status', None)
        commands = execution.pop('commands')
        assert isinstance(commands, Sequence)
        actions = data['adaptive_actions']
        assert isinstance(actions, Sequence)
        return Experience(
            experience_id=str(data['experience_id']),
            trial_ref=str(data['trial_ref']),
            recorded_at=float(str(data['recorded_at'])),
            hardware=_build(HardwareConfig, data['hardware']),
            object_context=context_from_dict(OBJECT_ATTRIBUTES, _mapping(data['object_context'])),
            environment_context=context_from_dict(
                ENVIRONMENT_ATTRIBUTES, _mapping(data['environment_context'])
            ),
            initial_parameters=_build(ParameterSet, data['initial_parameters']),
            observations=_build(ObservationSummary, data['observations']),
            adaptive_actions=tuple(_build(AdaptiveAction, a) for a in actions),
            final_parameters=_build(ParameterSet, data['final_parameters']),
            parameter_selection=_build(ParameterSelection, data['parameter_selection']),
            execution=ExecutionSummary(
                commands=tuple(_build(CommandStatus, c) for c in commands),
                **execution,  # type: ignore[arg-type]
            ),
            outcome=OutcomeEvidence.from_dict(_mapping(data['outcome'])),
            measurement_validity=MeasurementValidity.from_dict(
                _mapping(data['measurement_validity'])
            ),
            provenance=Provenance(dict(_mapping(data['provenance']))),  # type: ignore[arg-type]
            schema_version=str(version),
        )
    except (ContextError, EvidenceError) as error:
        raise ExperienceError(str(error)) from error
    except (KeyError, TypeError, ValueError, AssertionError) as error:
        if isinstance(error, ExperienceError):
            raise
        raise ExperienceError(f'malformed experience: {error!r}') from error


def upgrade_v1(data: Mapping[str, object]) -> dict[str, object]:
    """
    Return the grasp-experience/2 payload of a stored grasp-experience/1 one.

    Nothing is inferred: attributes and fields version 1 did not record are
    unavailable (noted ``NOT_IN_V1``) or None; the start time is the
    version-1 ``recorded_at`` (which was the trial's start); the parameter
    source follows from the policy, the only source version 1 knew. Raise
    IncompatibleSchemaError for another schema and ExperienceError for a
    malformed payload or one whose ``external_load`` was available (it has
    no version-2 counterpart that could be chosen without guessing).
    """
    if not isinstance(data, Mapping) or data.get('schema_version') != SCHEMA_VERSION_V1:
        raise IncompatibleSchemaError(f'not a {SCHEMA_VERSION_V1!r} payload')
    try:
        objects = dict(_mapping(data['object_context']))
        environment = dict(_mapping(data['environment_context']))
        if set(objects) != set(OBJECT_ATTRIBUTES_V1) or set(environment) != set(
            ENVIRONMENT_ATTRIBUTES_V1
        ):
            raise ExperienceError('the version-1 contexts do not have the version-1 attributes')
        load = _mapping(environment.pop('external_load'))
        if load.get('source') != 'unavailable':
            raise ExperienceError(
                'an available version-1 external_load cannot be migrated without guessing '
                'whether it was expected or measured'
            )
        missing = {'source': 'unavailable', 'value': None, 'unit': '', 'note': NOT_IN_V1}
        execution = dict(_mapping(data['execution']))
        policy = execution.get('policy')
        if policy not in ('conventional', 'adaptive'):
            raise ExperienceError(f'a version-1 experience has no policy {policy!r}')
        execution['started_at'] = data['recorded_at']
        execution['finished_at'] = None
        provenance = dict(_mapping(data['provenance']))
        provenance['schema_lineage'] = f'{SCHEMA_VERSION_V1}>{SCHEMA_VERSION}'
        upgraded = dict(data)
        upgraded.update(
            schema_version=SCHEMA_VERSION,
            object_context={n: objects.get(n, missing) for n in OBJECT_ATTRIBUTES},
            environment_context={n: environment.get(n, missing) for n in ENVIRONMENT_ATTRIBUTES},
            initial_parameters={**_mapping(data['initial_parameters']), 'hold_effort': None},
            final_parameters={**_mapping(data['final_parameters']), 'hold_effort': None},
            parameter_selection={
                'source': 'frozen_profile' if policy == 'conventional' else 'adaptive_frozen',
                'decision_ref': None,
            },
            execution=execution,
            provenance=provenance,
        )
    except KeyError as error:
        raise ExperienceError(f'malformed version-1 experience: {error!r}') from error
    experience_from_dict(upgraded)  # the result is a valid version-2 experience
    return upgraded


def _build[T](cls: type[T], value: object) -> T:
    """Return ``cls`` built from the mapping ``value`` (its fields exactly)."""
    return cls(**_mapping(value))


def _mapping(value: object) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise ExperienceError(f'expected a mapping, got {type(value).__name__}')
    return value

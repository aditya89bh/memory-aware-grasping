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
Typed, immutable records of the grasping application.

Every value carries its unit and meaning. A native parameter names the
physical quantity it limits (for example a tendon force limit in N or a
driver torque limit in N*m), so that incompatible quantities are never
compared or exchanged. Times are recorded on two clocks: the monotonic
clock of the host (durations, deadlines) and the wall clock (provenance).
Simulation time is kept with observations (``GripperObservation.stamp``).

Execution status (how a command ended) and grasp outcome (whether an
object is held) are separate: a command can succeed while the outcome is
UNKNOWN. These records are diagnostic data, not experience memory.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import Enum
import math
import time

from grasping_control.adapters.common import GripperObservation, NativeCommand
from grasping_control.capabilities import UNIT_DIMENSIONS


class RecordError(ValueError):
    """A record is incomplete or contradicts itself."""


class Operation(Enum):
    """Application operations (docs/architecture/0004, A)."""

    OPEN = 'open'  # move to an opening, no object expected
    MOVE = 'move'  # move to an aperture
    GRASP = 'grasp'  # close to grip an object: an attempt, not a guarantee
    HOLD = 'hold'  # maintain a validated grip (capability-gated)
    RELEASE = 'release'  # explicitly open to let go of an object
    STOP = 'stop'  # cease commanded motion (capability-gated)


# Operations that move the fingers to an aperture.
MOTION_OPERATIONS = (Operation.OPEN, Operation.MOVE, Operation.GRASP, Operation.RELEASE)


class ExecutionStatus(Enum):
    """How a command ended; says nothing about an object."""

    SUCCEEDED = 'succeeded'  # the gateway reports the goal finished
    REJECTED = 'rejected'  # refused before execution: no motion was commanded
    ABORTED = 'aborted'  # ended by the gateway or controller without success
    CANCELED = 'canceled'  # ended at the application's request
    TIMEOUT = 'timeout'  # a deadline expired (application or gateway)
    UNKNOWN = 'unknown'  # no reliable terminal status (e.g. communication loss)


class OutcomeLabel(Enum):
    """Physical grasp outcome."""

    SUCCESS = 'success'  # retention shown by sufficient independent evidence
    FAILURE = 'failure'  # non-retention shown by sufficient evidence
    UNKNOWN = 'unknown'  # evidence missing, stale, insufficient or contradictory


class MotionDisposition(Enum):
    """What is known about finger motion when a command ended."""

    STATIONARY = 'stationary'  # fresh observations show no motion
    MOVING = 'moving'  # fresh observations show motion
    UNKNOWN = 'unknown'  # not verified


# Semantic native quantities and their units. Speed is a limit of the
# reference ramp, not a measured velocity; effort is a limit of a simulated
# actuator, not a force on an object.
NATIVE_SEMANTICS = {
    'finger_reference_speed': 'm/s',  # Franka: one finger's reference rate
    'driver_reference_speed': 'rad/s',  # Robotiq: the driver angle's reference rate
    'actuator_tendon_force_limit': 'N',  # Franka: tendon force shared by both fingers
    'driver_torque_limit': 'N*m',  # Robotiq: actuator torque on the driver tendon
}
SPEED_SEMANTICS = ('finger_reference_speed', 'driver_reference_speed')
EFFORT_SEMANTICS = ('actuator_tendon_force_limit', 'driver_torque_limit')


@dataclass(frozen=True)
class Stamp:
    """A moment on the host's monotonic clock and on the wall clock."""

    monotonic: float  # s, time.monotonic(): durations and deadlines only
    wall: float  # s since the epoch, time.time(): provenance only

    @classmethod
    def now(cls) -> Stamp:
        """Return the current moment."""
        return cls(time.monotonic(), time.time())

    def __post_init__(self) -> None:
        """Require finite times."""
        if not (math.isfinite(self.monotonic) and math.isfinite(self.wall)):
            raise RecordError('a stamp needs finite times')

    def seconds_since(self, earlier: Stamp) -> float:
        """Return the monotonic time elapsed since ``earlier``."""
        return self.monotonic - earlier.monotonic


def _finite(value: float, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise RecordError(f'{what} must be a number, got {value!r}')
    if not math.isfinite(value):
        raise RecordError(f'{what} must be finite, got {value}')
    return float(value)


def _identifier(value: str, what: str) -> None:
    if not isinstance(value, str) or not value.strip():
        raise RecordError(f'{what} must be a non-empty string')


@dataclass(frozen=True)
class NativeParameter:
    """A native command parameter: value, unit and the quantity it is."""

    value: float
    unit: str
    quantity: str  # a key of NATIVE_SEMANTICS

    def __post_init__(self) -> None:
        """Require a known quantity in its own unit and a finite value."""
        expected = NATIVE_SEMANTICS.get(self.quantity)
        if expected is None:
            raise RecordError(
                f'unknown native quantity {self.quantity!r}; known: {sorted(NATIVE_SEMANTICS)}'
            )
        if self.unit not in UNIT_DIMENSIONS:
            raise RecordError(f'unknown unit {self.unit!r}')
        if self.unit != expected:
            raise RecordError(f'{self.quantity} is in {expected}, not {self.unit}')
        _finite(self.value, self.quantity)

    @property
    def kind(self) -> str:
        """Return 'speed' or 'effort'."""
        return 'speed' if self.quantity in SPEED_SEMANTICS else 'effort'

    def comparable_to(self, other: NativeParameter) -> bool:
        """Return whether ``other`` is the same physical quantity (same semantics)."""
        return self.quantity == other.quantity


@dataclass(frozen=True)
class GraspCommand:
    """An application command, as requested."""

    command_id: str
    operation: Operation
    gripper_id: str
    backend_id: str
    aperture_m: float | None = None  # opening between the fingers or pads
    speed: NativeParameter | None = None  # None: resolve to the default
    effort: NativeParameter | None = None  # None: resolve to the default
    timeout_s: float | None = None  # application execution budget; None: default
    profile_id: str | None = None  # the controller profile that issued it
    created: Stamp = field(default_factory=Stamp.now)

    def __post_init__(self) -> None:
        """Check structure: identifiers, finite values, parameter kinds."""
        for name in ('command_id', 'gripper_id', 'backend_id'):
            _identifier(getattr(self, name), name)
        if not isinstance(self.operation, Operation):
            raise RecordError(f'operation must be an Operation, got {self.operation!r}')
        if self.aperture_m is not None:
            _finite(self.aperture_m, 'aperture_m')
        if self.speed is not None and self.speed.kind != 'speed':
            raise RecordError(f'speed is a {self.speed.quantity}')
        if self.effort is not None and self.effort.kind != 'effort':
            raise RecordError(f'effort is a {self.effort.quantity}')
        if self.timeout_s is not None and not _finite(self.timeout_s, 'timeout_s') > 0.0:
            raise RecordError(f'timeout_s must be positive, got {self.timeout_s}')
        if self.operation in (Operation.MOVE, Operation.GRASP) and self.aperture_m is None:
            raise RecordError(f'{self.operation.value} needs aperture_m')


@dataclass(frozen=True)
class ResolvedCommand:
    """A command with every parameter explicit, and its native translation."""

    request: GraspCommand
    aperture_m: float
    speed: NativeParameter | None  # None only where the backend has no speed input
    effort: NativeParameter | None  # None only where the backend has no effort input
    timeout_s: float
    native: NativeCommand
    defaults_applied: tuple[str, ...] = ()  # parameters taken from defaults

    def __post_init__(self) -> None:
        """Check the resolved values."""
        _finite(self.aperture_m, 'aperture_m')
        if not _finite(self.timeout_s, 'timeout_s') > 0.0:
            raise RecordError('timeout_s must be positive')
        if (self.speed is None) != (self.native.speed is None):
            raise RecordError('the native command and the resolved speed disagree')
        if (self.effort is None) != (self.native.effort is None):
            raise RecordError('the native command and the resolved effort disagree')

    @property
    def command_id(self) -> str:
        """Return the command's identifier."""
        return self.request.command_id


@dataclass(frozen=True)
class ObservationSnapshot:
    """An application observation with its clocks and provenance."""

    observation: GripperObservation  # readings; stamp in simulation (ROS) time
    backend_id: str
    received: Stamp  # when the application took it
    clock: str = 'ros'  # clock domain of observation.stamp
    source: str = '/joint_states'

    @property
    def gripper_id(self) -> str:
        """Return the gripper the readings are from."""
        return self.observation.gripper_id


@dataclass(frozen=True)
class CommandResult:
    """How one command ended: execution status only, never a grasp outcome."""

    command_id: str
    request: GraspCommand
    status: ExecutionStatus
    resolved: ResolvedCommand | None = None  # None if rejected before resolution
    accepted: bool = False  # the gateway accepted the goal
    reason: str = ''
    errors: tuple[str, ...] = ()  # validation or gateway error codes and messages
    gateway_outcome: str | None = None  # the gateway's outcome (grasping_control.execution)
    action_status: int | None = None  # action_msgs/GoalStatus code
    reached_goal: bool | None = None  # within tolerance of the target; not a secure grasp
    stalled: bool | None = None  # stopped before the target; not a grasp
    started: Stamp = field(default_factory=Stamp.now)
    accepted_at: Stamp | None = None
    finished: Stamp | None = None
    late: bool = False  # the terminal response arrived after the application deadline
    cancel_requested: bool = False
    cancel_acknowledged: bool | None = None  # None: not requested or no response
    final_observation: ObservationSnapshot | None = None
    motion: MotionDisposition = MotionDisposition.UNKNOWN

    def __post_init__(self) -> None:
        """Reject contradictory results."""
        _identifier(self.command_id, 'command_id')
        if self.command_id != self.request.command_id:
            raise RecordError('the result is for another command')
        if self.resolved is not None and self.resolved.request != self.request:
            raise RecordError('the resolved command is for another request')
        if self.status is ExecutionStatus.REJECTED and self.accepted:
            raise RecordError('an accepted goal cannot be rejected')
        if self.status is ExecutionStatus.SUCCEEDED and not self.accepted:
            raise RecordError('a goal that was not accepted cannot succeed')
        if self.status is ExecutionStatus.SUCCEEDED and self.late:
            raise RecordError('a late response is not an on-time success')
        if self.cancel_acknowledged is not None and not self.cancel_requested:
            raise RecordError('a cancel was acknowledged but never requested')
        if self.status is not ExecutionStatus.SUCCEEDED and not self.reason:
            raise RecordError(f'a {self.status.value} result needs a reason')
        if self.accepted_at is not None and not self.accepted:
            raise RecordError('accepted_at without acceptance')

    @property
    def duration_s(self) -> float | None:
        """Return the monotonic time from start to the terminal response."""
        return None if self.finished is None else self.finished.seconds_since(self.started)


@dataclass(frozen=True)
class ObservationWindow:
    """The interval over which outcome evidence was collected."""

    start: Stamp
    end: Stamp

    def __post_init__(self) -> None:
        """Require start <= end."""
        if self.end.monotonic < self.start.monotonic:
            raise RecordError('an observation window ends before it starts')

    @property
    def duration_s(self) -> float:
        """Return the window's length (monotonic)."""
        return self.end.seconds_since(self.start)


@dataclass(frozen=True)
class GraspOutcome:
    """The classified physical outcome of a trial."""

    trial_id: str
    label: OutcomeLabel
    reason: str
    rule_version: str
    evidence: tuple[str, ...] = ()  # identifiers of the evidence used
    window: ObservationWindow | None = None

    def __post_init__(self) -> None:
        """Require a reason and, for a definite label, evidence over a window."""
        _identifier(self.trial_id, 'trial_id')
        _identifier(self.rule_version, 'rule_version')
        if not self.reason:
            raise RecordError('an outcome needs a reason')
        if self.label is not OutcomeLabel.UNKNOWN and (not self.evidence or self.window is None):
            raise RecordError(f'{self.label.value} needs evidence over an observation window')


@dataclass(frozen=True)
class GraspRecord:
    """One trial of the application: diagnostic data, not experience memory."""

    trial_id: str
    gripper_id: str
    backend_id: str
    profile_id: str | None
    profile_version: str | None
    task_context: Mapping[str, str]  # declared task inputs only
    command_ids: tuple[str, ...]
    results: tuple[CommandResult, ...]
    outcome: GraspOutcome | None
    started: Stamp
    finished: Stamp
    retries: int = 0
    errors: tuple[str, ...] = ()
    provenance: Mapping[str, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        """Check identifiers and that results and outcome belong to this trial."""
        for name in ('trial_id', 'gripper_id', 'backend_id'):
            _identifier(getattr(self, name), name)
        if len(set(self.command_ids)) != len(self.command_ids):
            raise RecordError('a command id is repeated')
        unknown = {r.command_id for r in self.results} - set(self.command_ids)
        if unknown:
            raise RecordError(f'results for commands not in the trial: {sorted(unknown)}')
        if self.outcome is not None and self.outcome.trial_id != self.trial_id:
            raise RecordError('the outcome is for another trial')
        if self.retries < 0:
            raise RecordError('retries cannot be negative')
        if self.finished.monotonic < self.started.monotonic:
            raise RecordError('a trial finishes before it starts')

    @property
    def duration_s(self) -> float:
        """Return the trial's duration (monotonic)."""
        return self.finished.seconds_since(self.started)

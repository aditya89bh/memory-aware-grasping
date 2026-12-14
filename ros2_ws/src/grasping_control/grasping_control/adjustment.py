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
Effort adjustment: the typed request, its answer and its bounds (04B, WP B).

An effort adjustment changes the effort limit of the grasp the gateway is
executing (or retaining, see below) **without** a new trajectory: the
gateway sets the same PID output clamp it sets for every goal
(``gateway.effort_parameters``), and nothing else. A new goal would restart
the position reference at the measured position, which first lowers the
force (04A, section E); the clamp adjustment does not.

The gateway is the only authority: a policy asks it with an
``EffortAdjustmentRequest`` (``grasping_interfaces/srv/AdjustEffort`` on
``/gripper/adjust_effort``) and never touches the PID or its parameters.
The request carries:

- ownership: the gateway goal it applies to (``owner_goal_id``) and the
  application's command id of that goal;
- native units: the joint and effort unit must be the gateway's own (N for
  the Franka hand's actuator tendon force limit, N*m for the Robotiq
  driver torque limit; never converted);
- the requested effort and the effort the client believes is applied now;
- execution identifiers: a unique ``adjustment_id`` and a deadline.

The answer (``EffortAdjustmentResult``) says whether the clamp was set and,
if not, why (``Code``), with the limits that apply. **An acknowledgment
establishes that the limit was set, not the actual force, a grip, or that
the object is retained.**
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

ADJUST_SERVICE = '/gripper/adjust_effort'
EFFORT_UNITS = {'franka_hand': 'N', 'robotiq_2f85': 'N*m'}


# Default bounds of an adjustment, per gateway: 60 % of the effort range per
# step (Franka 58.8 N, Robotiq 2.7 N*m: a doubling of the frozen grasp
# effort is one step), at most ten adjustments a second. Provisional
# engineering limits, not derived from hardware; a controller's own
# configuration may only be stricter.
DEFAULT_STEP_FRACTION = 0.6
DEFAULT_MIN_INTERVAL_S = 0.1
DEFAULT_MIN_DEADLINE_S = 0.05
# Two limits closer than this (relative) are the same limit.
EFFORT_MATCH = 1e-6


class Code(Enum):
    """The answer to an adjustment request."""

    APPLIED = 'applied'
    INVALID_REQUEST = 'invalid_request'  # malformed: non-finite, wrong joint or unit, no id
    UNSUPPORTED = 'unsupported'  # the backend has no effort input
    NO_GRASP = 'no_grasp'  # no active or retained goal to adjust
    NOT_OWNER = 'not_owner'  # the request names another goal than the one executing
    CANCELLATION_PENDING = 'cancellation_pending'  # the goal is being cancelled
    RECOVERY_REQUIRED = 'recovery_required'  # the goal ended without a confirmed state
    CONFLICT = 'conflict'  # another adjustment or a goal is setting the limit
    DUPLICATE = 'duplicate'  # the adjustment id was used before
    OUT_OF_RANGE = 'out_of_range'  # outside the gripper's effort range
    STEP_TOO_LARGE = 'step_too_large'  # changes the limit by more than max_step
    TOO_SOON = 'too_soon'  # less than min_interval after the previous adjustment
    STALE_EXPECTATION = 'stale_expectation'  # expected_effort is not the applied limit
    DEADLINE_TOO_SHORT = 'deadline_too_short'  # the gateway cannot answer within it
    NOT_APPLIED = 'not_applied'  # the parameter service refused, failed or timed out
    # Application side only: no answer within the request's deadline; the
    # limit may still have been set (unknown until a late answer).
    DEADLINE_EXPIRED = 'deadline_expired'


class Phase(Enum):
    """Which goal an adjustment was bound to."""

    ACTIVE = 'active'  # the goal is executing
    RETAINED = 'retained'  # the goal succeeded and its target is still commanded


@dataclass(frozen=True)
class AdjustmentBounds:
    """How far and how often the effort limit may be adjusted, in native units."""

    low: float
    high: float
    unit: str
    max_step: float  # largest change of one adjustment
    min_interval_s: float  # between two applied adjustments (monotonic)
    min_deadline_s: float = DEFAULT_MIN_DEADLINE_S  # a shorter client deadline cannot be met

    @classmethod
    def default(
        cls,
        low: float,
        high: float,
        unit: str,
        max_step: float = 0.0,
        min_interval_s: float = DEFAULT_MIN_INTERVAL_S,
    ) -> AdjustmentBounds:
        """Return bounds over [low, high]; ``max_step`` 0: the default fraction of the range."""
        step = max_step if max_step > 0.0 else DEFAULT_STEP_FRACTION * (high - low)
        return cls(low, high, unit, step, min_interval_s)

    def __post_init__(self) -> None:
        """Reject unusable bounds."""
        values = (self.low, self.high, self.max_step, self.min_interval_s, self.min_deadline_s)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('adjustment bounds must be finite')
        if not 0.0 < self.low <= self.high:
            raise ValueError(f'effort range [{self.low}, {self.high}] is not usable')
        if self.max_step <= 0.0 or self.min_interval_s < 0.0 or self.min_deadline_s <= 0.0:
            raise ValueError('max_step and min_deadline_s must be positive, min_interval_s >= 0')


@dataclass(frozen=True)
class EffortAdjustmentRequest:
    """A request to change the effort limit of the owned grasp."""

    adjustment_id: str
    owner_goal_id: str  # hex id of the gateway goal
    command_id: str  # the application's command id (provenance)
    joint: str
    unit: str
    requested_effort: float
    expected_effort: float  # the limit the client believes is applied
    deadline_s: float  # how long the client waits for the answer

    def problems(self) -> list[str]:
        """Return what makes the request malformed (empty if nothing)."""
        found = [
            f'{name} is empty'
            for name in ('adjustment_id', 'owner_goal_id', 'command_id', 'joint', 'unit')
            if not getattr(self, name).strip()
        ]
        for name in ('requested_effort', 'expected_effort', 'deadline_s'):
            value = getattr(self, name)
            if not math.isfinite(value):
                found.append(f'{name} is not finite')
            elif value <= 0.0:
                found.append(f'{name} must be positive')
        return found

    def to_message(self, message: object) -> object:
        """Fill an AdjustEffort.Request ``message`` and return it."""
        for name, value in (
            ('adjustment_id', self.adjustment_id),
            ('owner_goal_id', self.owner_goal_id),
            ('command_id', self.command_id),
            ('joint', self.joint),
            ('unit', self.unit),
            ('requested_effort', float(self.requested_effort)),
            ('expected_effort', float(self.expected_effort)),
            ('deadline', float(self.deadline_s)),
        ):
            setattr(message, name, value)
        return message

    @classmethod
    def from_message(cls, message: object) -> EffortAdjustmentRequest:
        """Return the request of an AdjustEffort.Request."""
        get = message.__getattribute__
        return cls(
            str(get('adjustment_id')),
            str(get('owner_goal_id')),
            str(get('command_id')),
            str(get('joint')),
            str(get('unit')),
            float(get('requested_effort')),
            float(get('expected_effort')),
            float(get('deadline')),
        )


@dataclass(frozen=True)
class EffortAdjustmentResult:
    """The gateway's answer: whether the limit was set, never the actual force."""

    adjustment_id: str
    code: Code
    message: str
    goal_id: str = ''
    phase: Phase | None = None
    previous_effort: float | None = None
    applied_effort: float | None = None  # the limit now (the previous one if not applied)
    bounds: AdjustmentBounds | None = None
    sim_stamp: float | None = None  # simulation time of the last joint state when answered
    latency_s: float | None = None  # monotonic, from receipt to the answer
    # Of latency_s, the call that set the limit at the actuator interface
    # (the simulator's parameter service): time the gateway does not control.
    actuation_latency_s: float | None = None

    def __post_init__(self) -> None:
        """Require a message for a refusal and a bound goal for an applied limit."""
        if self.code is not Code.APPLIED and not self.message:
            raise ValueError(f'a {self.code.value} answer needs a message')
        if self.code is Code.APPLIED and (
            not self.goal_id or self.phase is None or self.applied_effort is None
        ):
            raise ValueError('an applied adjustment needs its goal, phase and effort')

    @property
    def applied(self) -> bool:
        """Return whether the limit was set (not that any force was reached)."""
        return self.code is Code.APPLIED

    def to_message(self, response: object) -> object:
        """Fill an AdjustEffort.Response and return it (NaN where there is no value)."""
        bounds = self.bounds
        for name, value in (
            ('applied', self.applied),
            ('code', self.code.value),
            ('message', self.message),
            ('goal_id', self.goal_id),
            ('phase', '' if self.phase is None else self.phase.value),
            ('previous_effort', _nan(self.previous_effort)),
            ('applied_effort', _nan(self.applied_effort)),
            ('effort_min', _nan(None if bounds is None else bounds.low)),
            ('effort_max', _nan(None if bounds is None else bounds.high)),
            ('max_step', _nan(None if bounds is None else bounds.max_step)),
            ('min_interval', _nan(None if bounds is None else bounds.min_interval_s)),
            ('sim_stamp', _nan(self.sim_stamp)),
            ('latency', _nan(self.latency_s)),
            ('actuation_latency', _nan(self.actuation_latency_s)),
        ):
            setattr(response, name, value)
        return response

    @classmethod
    def from_message(
        cls, adjustment_id: str, response: object, unit: str
    ) -> EffortAdjustmentResult:
        """Return the result of an AdjustEffort.Response (``unit``: the request's)."""
        get = response.__getattribute__
        try:
            code = Code(str(get('code')))
        except ValueError:
            code = Code.NOT_APPLIED
        phase_name = str(get('phase'))
        low, high = _value(get('effort_min')), _value(get('effort_max'))
        step, interval = _value(get('max_step')), _value(get('min_interval'))
        bounds = None
        if low is not None and high is not None and step is not None and interval is not None:
            try:
                bounds = AdjustmentBounds(low, high, unit, step, interval)
            except ValueError:
                bounds = None  # unset fields of a malformed answer
        return cls(
            adjustment_id,
            code,
            str(get('message')) or code.value,
            str(get('goal_id')),
            Phase(phase_name) if phase_name else None,
            _value(get('previous_effort')),
            _value(get('applied_effort')),
            bounds,
            _value(get('sim_stamp')),
            _value(get('latency')),
            _value(get('actuation_latency')),
        )


def _same(expected: float, current: float) -> bool:
    return abs(expected - current) <= EFFORT_MATCH * max(abs(expected), abs(current), 1.0)


def _nan(value: float | None) -> float:
    return math.nan if value is None else float(value)


def _value(value: object) -> float | None:
    number = float(value)  # type: ignore[arg-type]
    return number if math.isfinite(number) else None


@dataclass(frozen=True)
class Decision:
    """Whether the gateway may apply an adjustment, and to which goal."""

    code: Code
    message: str
    goal_id: str = ''
    phase: Phase | None = None
    previous_effort: float | None = None

    @property
    def allowed(self) -> bool:
        """Return whether the adjustment may be applied."""
        return self.code is Code.APPLIED


RECOVERY_OUTCOMES = ('timeout', 'execution_failed')  # the goal ended without a confirmed state
ENDED_KEPT = 64  # ended goals remembered, to answer late requests precisely


class EffortArbiter:
    """
    The gateway's record of which goal owns the effort limit (no ROS, no I/O).

    The gateway reports each goal's start, the limit it set for it,
    cancellation requests and the goal's end; ``check`` decides an
    adjustment request against that record, and ``begin`` / ``applied`` /
    ``failed`` bracket the parameter call.

    Lifecycle of the owner:

    - **active**: from the goal's start; adjustable once the gateway has
      set the goal's own limit;
    - **retained**: after the goal *succeeded*, while no other goal has
      started (its target is still commanded and the clamp persists), if
      ``retain`` is set (the trajectory backend: joint_trajectory_controller
      holds its last point). Not a verified hold;
    - otherwise none. A cancellation the gateway accepted makes requests
      ``CANCELLATION_PENDING`` until the goal ends; a goal that ended
      ``timeout`` or ``execution_failed`` is ``RECOVERY_REQUIRED``; a new
      goal (a release, an opening, a new grasp) ends the previous owner.

    Only one adjustment is applied at a time (``CONFLICT`` otherwise), and
    none while a goal is still setting its own limit.
    """

    def __init__(self, joint: str, bounds: AdjustmentBounds | None, retain: bool = True) -> None:
        """Arbitrate ``joint``'s effort limit within ``bounds`` (None: no effort input)."""
        self.joint = joint
        self.bounds = bounds
        self.retain = retain
        self.last_applied: float | None = None  # monotonic time of the last applied adjustment
        self.seen: dict[str, None] = {}  # adjustment ids already received (ordered)
        self.active: str | None = None  # the executing goal (hex id)
        self.retained: str | None = None  # the succeeded goal whose target is still commanded
        self.effort: float | None = None  # the limit the gateway last set; None: unknown
        self.busy: str | None = None  # the adjustment being applied
        self.cancelling: set[str] = set()
        self.ended: dict[str, str] = {}  # goal id -> outcome

    def goal_started(self, goal_id: str) -> None:
        """Record that ``goal_id`` executes now (it will set its own limit)."""
        self.active = goal_id
        self.retained = None
        self.effort = None

    def goal_effort(self, goal_id: str, effort: float) -> None:
        """Record the limit the gateway set for ``goal_id``."""
        if goal_id == self.active:
            self.effort = effort

    def cancel_requested(self, goal_id: str) -> None:
        """Record that the gateway accepted a cancellation of ``goal_id``."""
        self.cancelling.add(goal_id)

    def goal_ended(self, goal_id: str, outcome: str = '') -> None:
        """Record that ``goal_id`` ended with ``outcome`` (an execution Outcome value)."""
        self.cancelling.discard(goal_id)
        self.ended[goal_id] = outcome
        while len(self.ended) > ENDED_KEPT:
            del self.ended[next(iter(self.ended))]
        if goal_id != self.active:
            return
        self.active = None
        if self.retain and outcome == 'succeeded' and self.effort is not None:
            self.retained = goal_id
        else:
            self.effort = None

    def owner(self, goal_id: str) -> tuple[Phase | None, Decision | None]:
        """Return the phase ``goal_id`` owns the limit in, or the refusal."""
        if goal_id == self.active:
            return Phase.ACTIVE, None
        if goal_id == self.retained:
            return Phase.RETAINED, None
        outcome = self.ended.get(goal_id)
        if outcome in RECOVERY_OUTCOMES:
            return None, Decision(
                Code.RECOVERY_REQUIRED, f'goal {goal_id} ended {outcome}: its state is unconfirmed'
            )
        if outcome is not None:
            replaced = '' if self.active is None else f'; goal {self.active} executes now'
            return None, Decision(
                Code.NO_GRASP, f'goal {goal_id} ended {outcome or "without an outcome"}{replaced}'
            )
        if self.active is None and self.retained is None:
            return None, Decision(Code.NO_GRASP, 'no goal is executing or retained')
        return None, Decision(
            Code.NOT_OWNER, f'goal {goal_id} is not the executing or retained goal'
        )

    def check(self, request: EffortAdjustmentRequest, now: float = 0.0) -> Decision:
        """Return whether ``request`` may be applied at ``now`` (monotonic s)."""
        decision = self._check(request, now)
        if request.adjustment_id.strip():
            self.seen[request.adjustment_id] = None
            while len(self.seen) > ENDED_KEPT * 16:
                del self.seen[next(iter(self.seen))]
        return decision

    def _check(self, request: EffortAdjustmentRequest, now: float) -> Decision:
        bounds = self.bounds
        if bounds is None:
            return Decision(Code.UNSUPPORTED, 'this backend has no effort input')
        if request.adjustment_id in self.seen:
            return Decision(
                Code.DUPLICATE, f'adjustment {request.adjustment_id} was received before'
            )
        problems = request.problems()
        if request.joint.strip() and request.joint != self.joint:
            problems.append(f'joint {request.joint!r} is not the gateway joint {self.joint!r}')
        if request.unit.strip() and request.unit != bounds.unit:
            problems.append(f'unit {request.unit!r} is not the effort unit {bounds.unit!r}')
        if problems:
            return Decision(Code.INVALID_REQUEST, '; '.join(problems))
        goal_id = request.owner_goal_id
        phase, refusal = self.owner(goal_id)
        if refusal is not None:
            return refusal
        if goal_id in self.cancelling:
            return Decision(
                Code.CANCELLATION_PENDING, f'goal {goal_id} is being cancelled', goal_id, phase
            )
        if self.busy is not None:
            return Decision(
                Code.CONFLICT, f'adjustment {self.busy} is being applied', goal_id, phase
            )
        if self.effort is None:
            return Decision(
                Code.CONFLICT,
                'the effort limit is not known (not set yet, or an adjustment failed)',
                goal_id,
                phase,
            )
        current = self.effort
        unit = bounds.unit
        limit: tuple[Code, str] | None = None
        if not bounds.low <= request.requested_effort <= bounds.high:
            limit = (
                Code.OUT_OF_RANGE,
                f'{request.requested_effort} {unit} is outside '
                f'[{bounds.low}, {bounds.high}] {unit}',
            )
        elif not _same(request.expected_effort, current):
            limit = (
                Code.STALE_EXPECTATION,
                f'the applied limit is {current} {unit}, not {request.expected_effort} {unit}',
            )
        elif abs(request.requested_effort - current) > bounds.max_step * (1.0 + EFFORT_MATCH):
            limit = (
                Code.STEP_TOO_LARGE,
                f'{current} -> {request.requested_effort} {unit} exceeds the step limit '
                f'{bounds.max_step} {unit}',
            )
        elif self.last_applied is not None and now - self.last_applied < bounds.min_interval_s:
            limit = (
                Code.TOO_SOON,
                f'{now - self.last_applied:.3f} s after the previous adjustment '
                f'(minimum {bounds.min_interval_s} s)',
            )
        elif request.deadline_s < bounds.min_deadline_s:
            limit = (
                Code.DEADLINE_TOO_SHORT,
                f'deadline {request.deadline_s} s is below {bounds.min_deadline_s} s',
            )
        if limit is not None:
            return Decision(limit[0], limit[1], goal_id, phase, current)
        return Decision(Code.APPLIED, 'effort limit may be set', goal_id, phase, current)

    def begin(self, adjustment_id: str) -> None:
        """Record that an allowed adjustment is being applied."""
        self.busy = adjustment_id

    def _owns(self, decision: Decision) -> bool:
        return decision.goal_id in (self.active, self.retained)

    def applied(self, decision: Decision, effort: float, now: float = 0.0) -> None:
        """Record that the gateway set ``effort`` for ``decision``'s goal at ``now``."""
        self.busy = None
        self.last_applied = now
        if self._owns(decision):
            self.effort = effort

    def failed(self, decision: Decision) -> None:
        """Record that setting the limit failed: it is unknown now (partly set or not)."""
        self.busy = None
        if self._owns(decision):
            self.effort = None

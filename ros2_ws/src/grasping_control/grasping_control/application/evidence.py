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
Evidence for grasp outcome classification.

Every piece of evidence states where it came from, when, over which
window, how valid it is, what kind of evidence it is and what it indicates
about the object. Evidence is built from application data only: command
results from the gateway and ``/joint_states`` readings through the
adapter. Nothing is invented: a quantity the gripper does not provide
(grasp force, object detection, motor current) yields no evidence.

Sources:

- ``gateway_result``: how a command ended (execution status, reached and
  stalled flags). Never evidence of an object by itself.
- ``joint_states``: finger readings over an observation window (measured
  for the Franka hand, estimated for the Robotiq 2F-85).
- ``task_declaration``: what the task declared (for example an object
  category). Context, not a measurement.
- ``retention_sensor``: an independent measurement of whether an object is
  held. **No such sensor exists in the current simulation**; the source
  exists so the rules can be specified and tested.
- ``evaluator``: simulator ground truth. Never accepted by the application
  classifier; evaluator records are kept separately.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from enum import Enum
import itertools

from grasping_control.adapters.common import ReadingStatus
from grasping_control.application.records import (
    CommandResult,
    ObservationSnapshot,
    ObservationWindow,
    RecordError,
    Stamp,
)

RULE_VERSION = 'grasp-outcome-rules/1'


class EvidenceSource(Enum):
    """Where evidence comes from (see the module documentation)."""

    GATEWAY_RESULT = 'gateway_result'
    JOINT_STATES = 'joint_states'
    TASK_DECLARATION = 'task_declaration'
    RETENTION_SENSOR = 'retention_sensor'  # none exists in the current simulation
    EVALUATOR = 'evaluator'  # never accepted by the application


class EvidenceType(Enum):
    """What the evidence is."""

    COMMAND_EXECUTION = 'command_execution'  # how a command ended
    APERTURE_SERIES = 'aperture_series'  # aperture readings over a window
    OBJECT_RETENTION = 'object_retention'  # a direct measurement of holding or not holding
    TASK_CONTEXT = 'task_context'  # declared task inputs


class Indication(Enum):
    """What the evidence says about the object."""

    RETAINED = 'retained'
    NOT_RETAINED = 'not_retained'
    NONE = 'none'  # nothing about the object


class Validity(Enum):
    """How far the evidence can be trusted."""

    MEASURED = 'measured'  # fresh measurements
    ESTIMATED = 'estimated'  # from a model that can be wrong
    STALE = 'stale'
    MISSING = 'missing'
    INVALID = 'invalid'
    DECLARED = 'declared'  # stated by the task, not observed

    @property
    def usable(self) -> bool:
        """Return whether the evidence describes the present (measured or estimated)."""
        return self in (Validity.MEASURED, Validity.ESTIMATED)


_FROM_READING = {
    ReadingStatus.MEASURED: Validity.MEASURED,
    ReadingStatus.ESTIMATED: Validity.ESTIMATED,
    ReadingStatus.STALE: Validity.STALE,
    ReadingStatus.MISSING: Validity.MISSING,
    ReadingStatus.INVALID: Validity.INVALID,
    ReadingStatus.OUT_OF_RANGE: Validity.INVALID,  # not physically meaningful
    ReadingStatus.UNAVAILABLE: Validity.MISSING,
}
# Order from best to worst, for combining readings.
_RANK = [Validity.MEASURED, Validity.ESTIMATED, Validity.STALE, Validity.MISSING, Validity.INVALID]

_ids = itertools.count(1)


def _next_id(prefix: str) -> str:
    return f'{prefix}-{next(_ids)}'


@dataclass(frozen=True)
class Evidence:
    """One piece of evidence."""

    evidence_id: str
    source: EvidenceSource
    evidence_type: EvidenceType
    observed: Stamp  # when the application obtained it
    validity: Validity
    indication: Indication = Indication.NONE
    window: ObservationWindow | None = None
    sample_stamp: float | None = None  # s, on ``clock``, of the newest sample used
    clock: str = 'ros'
    info: Mapping[str, object] = field(default_factory=dict)
    rule_version: str = RULE_VERSION

    def __post_init__(self) -> None:
        """Reject evidence that contradicts itself."""
        if not self.evidence_id:
            raise RecordError('evidence needs an identifier')
        if self.evidence_type is EvidenceType.COMMAND_EXECUTION:
            if self.indication is not Indication.NONE:
                raise RecordError('command completion is not evidence about an object')
            if self.source is not EvidenceSource.GATEWAY_RESULT:
                raise RecordError('command execution evidence comes from the gateway')
        if (
            self.evidence_type is EvidenceType.TASK_CONTEXT
            and self.indication is not Indication.NONE
        ):
            raise RecordError('declared task context is not a measurement')
        if self.indication is not Indication.NONE and not self.validity.usable:
            raise RecordError(f'{self.validity.value} evidence cannot indicate anything')


def command_evidence(result: CommandResult) -> Evidence:
    """Return how a command ended, as evidence (never about an object)."""
    observed = result.finished or result.started
    return Evidence(
        _next_id('command'),
        EvidenceSource.GATEWAY_RESULT,
        EvidenceType.COMMAND_EXECUTION,
        observed,
        Validity.MEASURED if result.finished is not None else Validity.MISSING,
        info={
            'command_id': result.command_id,
            'status': result.status.value,
            'reached_goal': result.reached_goal,
            'stalled': result.stalled,
            'gateway_outcome': result.gateway_outcome,
        },
    )


def aperture_evidence(snapshots: Sequence[ObservationSnapshot]) -> Evidence:
    """
    Return the aperture readings over the window the snapshots span.

    Validity is the worst of the readings (a single stale or missing
    reading makes the series stale or missing). The series records the
    first, last, minimum and maximum aperture; it indicates nothing about
    an object by itself.
    """
    if not snapshots:
        now = Stamp.now()
        return Evidence(
            _next_id('aperture'),
            EvidenceSource.JOINT_STATES,
            EvidenceType.APERTURE_SERIES,
            now,
            Validity.MISSING,
            window=ObservationWindow(now, now),
            info={'samples': 0, 'reason': 'no observations in the window'},
        )
    readings = [snapshot.observation['aperture'] for snapshot in snapshots]
    validity = max((_FROM_READING[r.status] for r in readings), key=_RANK.index)
    values = [r.value for r in readings if r.value is not None]
    info: dict[str, object] = {'samples': len(readings), 'unit': 'm'}
    reasons = sorted({r.reason for r in readings if r.reason})
    if reasons:
        info['reasons'] = reasons
    if values and validity.usable:
        info.update(first=values[0], last=values[-1], minimum=min(values), maximum=max(values))
    stamps = [s.observation.stamp for s in snapshots if s.observation.stamp is not None]
    return Evidence(
        _next_id('aperture'),
        EvidenceSource.JOINT_STATES,
        EvidenceType.APERTURE_SERIES,
        snapshots[-1].received,
        validity,
        window=ObservationWindow(snapshots[0].received, snapshots[-1].received),
        sample_stamp=max(stamps) if stamps else None,
        clock=snapshots[-1].clock,
        info=info,
    )


def task_evidence(context: Mapping[str, str]) -> Evidence:
    """Return the declared task context, as evidence (never a measurement)."""
    return Evidence(
        _next_id('task'),
        EvidenceSource.TASK_DECLARATION,
        EvidenceType.TASK_CONTEXT,
        Stamp.now(),
        Validity.DECLARED,
        info=dict(context),
    )

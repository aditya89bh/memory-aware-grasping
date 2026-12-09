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
"""Typed records of the grasping application (no ROS 2 graph)."""

import dataclasses
import math

from grasping_control.adapters.common import NativeCommand
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    GraspCommand,
    GraspOutcome,
    GraspRecord,
    NativeParameter,
    ObservationWindow,
    Operation,
    OutcomeLabel,
    RecordError,
    ResolvedCommand,
    Stamp,
)
import pytest

T0 = Stamp(100.0, 1.8e9)
T1 = Stamp(101.5, 1.8e9 + 1.5)


def _speed(value: float = 0.05) -> NativeParameter:
    return NativeParameter(value, 'm/s', 'finger_reference_speed')


def _effort(value: float = 20.0) -> NativeParameter:
    return NativeParameter(value, 'N', 'actuator_tendon_force_limit')


def _command(**changes: object) -> GraspCommand:
    fields: dict[str, object] = {
        'command_id': 'c1',
        'operation': Operation.GRASP,
        'gripper_id': 'franka_hand',
        'backend_id': 'trajectory',
        'aperture_m': 0.0,
        'created': T0,
    }
    fields.update(changes)
    return GraspCommand(**fields)  # type: ignore[arg-type]


def _resolved(command: GraspCommand | None = None) -> ResolvedCommand:
    return ResolvedCommand(
        command or _command(),
        0.0,
        _speed(),
        _effort(),
        5.0,
        NativeCommand('finger_joint1', 0.0, 0.05, 20.0),
        ('speed', 'effort', 'timeout_s'),
    )


def test_native_parameters_carry_their_quantity() -> None:
    torque = NativeParameter(5.0, 'N*m', 'driver_torque_limit')
    assert torque.kind == 'effort'
    assert _speed().kind == 'speed'
    assert not torque.comparable_to(_effort())
    assert _effort(5.0).comparable_to(_effort(60.0))


@pytest.mark.parametrize(
    'value, unit, quantity, message',
    [
        (20.0, 'N*m', 'actuator_tendon_force_limit', 'is in N, not N\\*m'),
        (5.0, 'N', 'driver_torque_limit', 'is in N\\*m, not N'),
        (1.0, 'm/s', 'driver_reference_speed', 'is in rad/s'),
        (1.0, 'A', 'motor_current', 'unknown native quantity'),
        (1.0, 'furlong', 'finger_reference_speed', 'unknown unit'),
        (math.nan, 'N', 'actuator_tendon_force_limit', 'finite'),
        (math.inf, 'm/s', 'finger_reference_speed', 'finite'),
        (True, 'N', 'actuator_tendon_force_limit', 'must be a number'),
    ],
)
def test_invalid_native_parameters(value: float, unit: str, quantity: str, message: str) -> None:
    with pytest.raises(RecordError, match=message):
        NativeParameter(value, unit, quantity)


def test_commands_are_immutable_and_checked() -> None:
    command = _command(speed=_speed(), effort=_effort(), timeout_s=3.0)
    with pytest.raises(dataclasses.FrozenInstanceError):
        command.aperture_m = 0.01  # type: ignore[misc]
    with pytest.raises(RecordError, match='speed is a'):
        _command(speed=_effort())
    with pytest.raises(RecordError, match='effort is a'):
        _command(effort=_speed())
    with pytest.raises(RecordError, match='needs aperture_m'):
        _command(aperture_m=None)
    with pytest.raises(RecordError, match='finite'):
        _command(aperture_m=math.nan)
    with pytest.raises(RecordError, match='positive'):
        _command(timeout_s=0.0)
    with pytest.raises(RecordError, match='non-empty'):
        _command(command_id=' ')
    # Opening without an aperture resolves to the widest opening later.
    assert _command(operation=Operation.OPEN, aperture_m=None).aperture_m is None


def test_resolved_commands_match_their_native_command() -> None:
    resolved = _resolved()
    assert resolved.command_id == 'c1'
    with pytest.raises(RecordError, match='speed disagree'):
        dataclasses.replace(resolved, speed=None)
    with pytest.raises(RecordError, match='effort disagree'):
        dataclasses.replace(resolved, native=NativeCommand('finger_joint1', 0.0, 0.05))


def test_results_never_contradict_themselves() -> None:
    command = _command()
    done = CommandResult(
        'c1',
        command,
        ExecutionStatus.SUCCEEDED,
        _resolved(command),
        accepted=True,
        reached_goal=False,
        stalled=True,
        started=T0,
        accepted_at=T0,
        finished=T1,
    )
    assert done.duration_s == pytest.approx(1.5)
    contradictions: list[dict[str, object]] = [
        {'status': ExecutionStatus.REJECTED, 'reason': 'x'},  # accepted and rejected
        {'accepted': False, 'accepted_at': None},  # success without acceptance
        {'late': True},  # late success
        {'cancel_acknowledged': True},  # acknowledged without a request
        {'status': ExecutionStatus.TIMEOUT},  # no reason
        {'command_id': 'c2'},
    ]
    for change in contradictions:
        with pytest.raises(RecordError):
            dataclasses.replace(done, **change)  # type: ignore[arg-type]
    rejected = CommandResult('c1', command, ExecutionStatus.REJECTED, reason='out of range')
    assert not rejected.accepted and rejected.duration_s is None


def test_definite_outcomes_need_evidence() -> None:
    window = ObservationWindow(T0, T1)
    assert window.duration_s == pytest.approx(1.5)
    unknown = GraspOutcome('t1', OutcomeLabel.UNKNOWN, 'no retention evidence', 'r1')
    assert unknown.evidence == ()
    for label in (OutcomeLabel.SUCCESS, OutcomeLabel.FAILURE):
        with pytest.raises(RecordError, match='needs evidence'):
            GraspOutcome('t1', label, 'reason', 'r1')
        GraspOutcome('t1', label, 'reason', 'r1', ('e1',), window)
    with pytest.raises(RecordError, match='needs a reason'):
        GraspOutcome('t1', OutcomeLabel.UNKNOWN, '', 'r1')
    with pytest.raises(RecordError, match='ends before'):
        ObservationWindow(T1, T0)


def test_records_belong_to_one_trial() -> None:
    command = _command()
    result = CommandResult('c1', command, ExecutionStatus.CANCELED, reason='deadline')
    outcome = GraspOutcome('t1', OutcomeLabel.UNKNOWN, 'canceled', 'r1')
    record = GraspRecord(
        't1',
        'franka_hand',
        'trajectory',
        'p',
        '1',
        {'object_category': 'cylinder'},
        ('c1',),
        (result,),
        outcome,
        T0,
        T1,
    )
    assert record.duration_s == pytest.approx(1.5)
    with pytest.raises(RecordError, match='not in the trial'):
        dataclasses.replace(record, command_ids=('c2',))
    with pytest.raises(RecordError, match='another trial'):
        dataclasses.replace(record, trial_id='t2')
    with pytest.raises(RecordError, match='repeated'):
        dataclasses.replace(record, command_ids=('c1', 'c1'))
    with pytest.raises(RecordError, match='negative'):
        dataclasses.replace(record, retries=-1)
    with pytest.raises(RecordError, match='before it starts'):
        dataclasses.replace(record, finished=T0, started=T1)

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
"""The grasp evidence model (no ROS 2 graph)."""

from grasping_control.adapters.common import GripperObservation, Reading, ReadingStatus
from grasping_control.application.evidence import (
    aperture_evidence,
    command_evidence,
    Evidence,
    EvidenceSource,
    EvidenceType,
    Indication,
    RULE_VERSION,
    task_evidence,
    Validity,
)
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    GraspCommand,
    ObservationSnapshot,
    Operation,
    RecordError,
    Stamp,
)
import pytest


def _snapshot(t: float, status: ReadingStatus, value: float | None) -> ObservationSnapshot:
    reason = '' if status in (ReadingStatus.MEASURED, ReadingStatus.ESTIMATED) else 'why'
    reading = Reading(status, 'm', value, reason)
    observation = GripperObservation('g', t, 0.01, {'aperture': reading})
    return ObservationSnapshot(observation, 'trajectory', Stamp(t, 1e9 + t))


def test_command_completion_is_not_evidence_about_an_object() -> None:
    command = GraspCommand('c1', Operation.GRASP, 'g', 'trajectory', 0.0)
    result = CommandResult(
        'c1',
        command,
        ExecutionStatus.SUCCEEDED,
        accepted=True,
        accepted_at=Stamp(1, 1),
        reached_goal=False,
        stalled=True,
        started=Stamp(0, 0),
        finished=Stamp(2, 2),
    )
    evidence = command_evidence(result)
    assert evidence.source is EvidenceSource.GATEWAY_RESULT
    assert evidence.indication is Indication.NONE
    assert evidence.info['stalled'] is True and evidence.info['status'] == 'succeeded'
    with pytest.raises(RecordError, match='not evidence about an object'):
        Evidence(
            'e',
            EvidenceSource.GATEWAY_RESULT,
            EvidenceType.COMMAND_EXECUTION,
            Stamp(0, 0),
            Validity.MEASURED,
            Indication.RETAINED,
        )


def test_aperture_series_summarise_the_window() -> None:
    snapshots = [
        _snapshot(1.0, ReadingStatus.MEASURED, 0.050),
        _snapshot(1.5, ReadingStatus.MEASURED, 0.049),
        _snapshot(2.0, ReadingStatus.MEASURED, 0.0495),
    ]
    evidence = aperture_evidence(snapshots)
    assert evidence.validity is Validity.MEASURED
    assert evidence.window is not None and evidence.window.duration_s == pytest.approx(1.0)
    assert evidence.sample_stamp == 2.0 and evidence.clock == 'ros'
    assert evidence.info['minimum'] == 0.049 and evidence.info['last'] == 0.0495
    assert evidence.indication is Indication.NONE
    assert evidence.rule_version == RULE_VERSION


@pytest.mark.parametrize(
    'statuses, validity',
    [
        ((ReadingStatus.MEASURED, ReadingStatus.ESTIMATED), Validity.ESTIMATED),
        ((ReadingStatus.ESTIMATED, ReadingStatus.STALE), Validity.STALE),
        ((ReadingStatus.MEASURED, ReadingStatus.MISSING), Validity.MISSING),
        ((ReadingStatus.INVALID, ReadingStatus.MEASURED), Validity.INVALID),
        ((ReadingStatus.UNAVAILABLE,), Validity.MISSING),
    ],
)
def test_the_worst_reading_decides_validity(
    statuses: tuple[ReadingStatus, ...], validity: Validity
) -> None:
    snapshots = [
        _snapshot(
            float(i),
            status,
            0.05
            if status in (ReadingStatus.MEASURED, ReadingStatus.ESTIMATED, ReadingStatus.STALE)
            else None,
        )
        for i, status in enumerate(statuses)
    ]
    evidence = aperture_evidence(snapshots)
    assert evidence.validity is validity
    if not validity.usable:
        assert 'minimum' not in evidence.info  # no values from unusable readings
        assert evidence.info['reasons'] == ['why']


def test_no_observations_is_missing_evidence() -> None:
    evidence = aperture_evidence([])
    assert evidence.validity is Validity.MISSING and evidence.info['samples'] == 0


def test_unusable_evidence_indicates_nothing() -> None:
    for validity in (Validity.STALE, Validity.MISSING, Validity.INVALID, Validity.DECLARED):
        with pytest.raises(RecordError, match='cannot indicate'):
            Evidence(
                'e',
                EvidenceSource.RETENTION_SENSOR,
                EvidenceType.OBJECT_RETENTION,
                Stamp(0, 0),
                validity,
                Indication.RETAINED,
            )


def test_task_context_is_declared_not_measured() -> None:
    evidence = task_evidence({'object_category': 'cylinder'})
    assert evidence.validity is Validity.DECLARED and not evidence.validity.usable
    assert evidence.info == {'object_category': 'cylinder'}
    with pytest.raises(RecordError, match='not a measurement'):
        Evidence(
            'e',
            EvidenceSource.TASK_DECLARATION,
            EvidenceType.TASK_CONTEXT,
            Stamp(0, 0),
            Validity.MEASURED,
            Indication.RETAINED,
        )

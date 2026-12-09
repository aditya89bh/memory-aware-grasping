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
Outcome classification against realistic application evidence.

Evidence is built through the real adapters' observations, as a policy
would see them. The application has no retention sensor, so the expected
result is mostly UNKNOWN; SUCCESS is unreachable from these sources.
"""

import ast
from pathlib import Path

from grasping_control.adapters.common import JointSample
from grasping_control.application.classifier import classify_grasp, EvaluatorEvidenceError
from grasping_control.application.evidence import (
    aperture_evidence,
    command_evidence,
    Evidence,
    EvidenceSource,
    EvidenceType,
    Indication,
    task_evidence,
    Validity,
)
from grasping_control.application.grippers import create_adapter
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    GraspCommand,
    ObservationSnapshot,
    Operation,
    OutcomeLabel,
    Stamp,
)
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
FRANKA = create_adapter(CATALOG, 'franka_hand', 'trajectory')
ROBOTIQ = create_adapter(CATALOG, 'robotiq_2f85', 'trajectory', CONFIG)


def _series(
    adapter: object, positions: tuple[float, ...], ages: tuple[float, ...] = ()
) -> Evidence:
    """Aperture evidence from 11 joint states over 1 s (optionally with ages)."""
    joints = ('finger_joint1', 'finger_joint2') if adapter is FRANKA else ('left_driver_joint',)
    snapshots = []
    for i in range(11):
        t = 20.0 + 0.1 * i
        age = ages[i] if ages else 0.01
        sample = JointSample(t - age, joints, positions)
        observation = adapter.observe(sample, t)  # type: ignore[attr-defined]
        snapshots.append(ObservationSnapshot(observation, 'trajectory', Stamp(t, 1e9 + t)))
    return aperture_evidence(snapshots)


def _result(status: ExecutionStatus, reached: bool, stalled: bool) -> Evidence:
    command = GraspCommand('c1', Operation.GRASP, 'g', 'trajectory', 0.0)
    accepted = status is not ExecutionStatus.REJECTED
    result = CommandResult(
        'c1',
        command,
        status,
        accepted=accepted,
        reason='' if status is ExecutionStatus.SUCCEEDED else 'x',
        accepted_at=Stamp(19.0, 1e9) if accepted else None,
        reached_goal=reached,
        stalled=stalled,
        started=Stamp(18.0, 1e9),
        finished=Stamp(19.5, 1e9),
    )
    return command_evidence(result)


@pytest.mark.parametrize(
    'status, reached, stalled',
    [
        (ExecutionStatus.SUCCEEDED, True, False),  # reached the target
        (ExecutionStatus.SUCCEEDED, False, True),  # stalled before it
        (ExecutionStatus.CANCELED, False, False),
        (ExecutionStatus.TIMEOUT, False, False),
        (ExecutionStatus.ABORTED, False, True),
        (ExecutionStatus.REJECTED, False, False),
    ],
)
def test_command_results_alone_are_unknown(
    status: ExecutionStatus, reached: bool, stalled: bool
) -> None:
    outcome = classify_grasp('t1', [_result(status, reached, stalled)])
    assert outcome.label is OutcomeLabel.UNKNOWN
    assert 'do not establish an outcome' in outcome.reason


def test_a_franka_stall_on_an_object_is_unknown() -> None:
    # Fingers stopped at 25 mm each (a 50 mm object, or a jam): measured,
    # but no evidence of what is between them.
    outcome = classify_grasp(
        't1', [_result(ExecutionStatus.SUCCEEDED, False, True), _series(FRANKA, (0.025, 0.025))]
    )
    assert outcome.label is OutcomeLabel.UNKNOWN


def test_an_empty_franka_closure_is_a_measured_failure() -> None:
    outcome = classify_grasp(
        't1', [_result(ExecutionStatus.SUCCEEDED, True, False), _series(FRANKA, (0.0, 0.0))]
    )
    assert outcome.label is OutcomeLabel.FAILURE
    assert outcome.window is not None and outcome.window.duration_s == pytest.approx(1.0)


def test_an_empty_robotiq_stall_stays_unknown() -> None:
    # The empty Robotiq stalls with its pads touching (0.789 rad): the
    # opening is an estimate, which is not sufficient evidence.
    evidence = _series(ROBOTIQ, (0.789,))
    assert evidence.validity is Validity.ESTIMATED and evidence.info['maximum'] == 0.0
    outcome = classify_grasp('t1', [_result(ExecutionStatus.SUCCEEDED, False, True), evidence])
    assert outcome.label is OutcomeLabel.UNKNOWN and 'estimates' in outcome.reason


def test_cancellation_and_timeout_are_not_failures() -> None:
    for status in (ExecutionStatus.CANCELED, ExecutionStatus.TIMEOUT):
        outcome = classify_grasp(
            't1', [_result(status, False, False), _series(FRANKA, (0.02, 0.02))]
        )
        assert outcome.label is OutcomeLabel.UNKNOWN, status


def test_stale_or_missing_observations_are_unknown() -> None:
    stale = _series(FRANKA, (0.0, 0.0), ages=(0.01,) * 10 + (2.0,))
    assert stale.validity is Validity.STALE
    assert classify_grasp('t1', [stale]).label is OutcomeLabel.UNKNOWN
    missing = aperture_evidence([])
    outcome = classify_grasp('t1', [missing])
    assert outcome.label is OutcomeLabel.UNKNOWN and 'missing' in outcome.reason


def test_declared_context_is_not_evidence() -> None:
    outcome = classify_grasp('t1', [task_evidence({'object_category': 'cylinder'})])
    assert outcome.label is OutcomeLabel.UNKNOWN


def test_contradictory_evidence_is_unknown() -> None:
    sensor = Evidence(
        's',
        EvidenceSource.RETENTION_SENSOR,
        EvidenceType.OBJECT_RETENTION,
        Stamp(21.0, 1e9),
        Validity.MEASURED,
        Indication.RETAINED,
        _series(FRANKA, (0.0, 0.0)).window,
    )
    outcome = classify_grasp('t1', [sensor, _series(FRANKA, (0.0, 0.0))])
    assert outcome.label is OutcomeLabel.UNKNOWN and 'contradictory' in outcome.reason


def test_evaluator_labels_never_reach_the_application() -> None:
    label = Evidence(
        'truth',
        EvidenceSource.EVALUATOR,
        EvidenceType.OBJECT_RETENTION,
        Stamp(21.0, 1e9),
        Validity.MEASURED,
        Indication.RETAINED,
        _series(FRANKA, (0.02, 0.02)).window,
    )
    with pytest.raises(EvaluatorEvidenceError):
        classify_grasp('t1', [label, _series(FRANKA, (0.02, 0.02))])


def test_application_code_does_not_import_the_simulation() -> None:
    # No application module imports grasping_simulation (ground truth,
    # evaluation records) or MuJoCo; evaluator records stay separate.
    for path in sorted((PACKAGE / 'grasping_control' / 'application').rglob('*.py')):
        tree = ast.parse(path.read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            modules = []
            if isinstance(node, ast.ImportFrom) and node.module:
                modules.append(node.module)
            elif isinstance(node, ast.Import):
                modules.extend(alias.name for alias in node.names)
            for module in modules:
                assert not module.startswith(('grasping_simulation', 'mujoco')), (path, module)

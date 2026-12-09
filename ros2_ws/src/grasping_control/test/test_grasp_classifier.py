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
"""The grasp outcome classifier's rules (no ROS 2 graph)."""

from grasping_control.application.classifier import (
    ClassifierSettings,
    classify_grasp,
    EvaluatorEvidenceError,
)
from grasping_control.application.evidence import (
    Evidence,
    EvidenceSource,
    EvidenceType,
    Indication,
    RULE_VERSION,
    Validity,
)
from grasping_control.application.records import ObservationWindow, OutcomeLabel, Stamp
import pytest

WINDOW = ObservationWindow(Stamp(10.0, 1e9), Stamp(11.0, 1e9 + 1))
SHORT = ObservationWindow(Stamp(10.0, 1e9), Stamp(10.2, 1e9 + 0.2))


def _retention(
    indication: Indication,
    validity: Validity = Validity.MEASURED,
    window: ObservationWindow = WINDOW,
    source: EvidenceSource = EvidenceSource.RETENTION_SENSOR,
    name: str = 'r',
) -> Evidence:
    return Evidence(
        name, source, EvidenceType.OBJECT_RETENTION, window.end, validity, indication, window
    )


def _aperture(maximum: float, validity: Validity = Validity.MEASURED) -> Evidence:
    info = {'minimum': maximum, 'maximum': maximum} if validity.usable else {}
    return Evidence(
        'a',
        EvidenceSource.JOINT_STATES,
        EvidenceType.APERTURE_SERIES,
        WINDOW.end,
        validity,
        window=WINDOW,
        info=info,
    )


def test_measured_retention_is_success() -> None:
    outcome = classify_grasp('t1', [_retention(Indication.RETAINED)])
    assert outcome.label is OutcomeLabel.SUCCESS
    assert outcome.evidence == ('r',) and outcome.window == WINDOW
    assert outcome.rule_version == RULE_VERSION


def test_measured_non_retention_is_failure() -> None:
    outcome = classify_grasp('t1', [_retention(Indication.NOT_RETAINED)])
    assert outcome.label is OutcomeLabel.FAILURE


def test_closing_on_nothing_is_failure_only_when_measured() -> None:
    closed = classify_grasp('t1', [_aperture(0.001)])
    assert closed.label is OutcomeLabel.FAILURE and 'nothing is between them' in closed.reason
    estimated = classify_grasp('t1', [_aperture(0.0, Validity.ESTIMATED)])
    assert estimated.label is OutcomeLabel.UNKNOWN and 'estimates' in estimated.reason
    holding_something = classify_grasp('t1', [_aperture(0.03)])
    assert holding_something.label is OutcomeLabel.UNKNOWN


def test_insufficient_evidence_is_unknown() -> None:
    for evidence in (
        _retention(Indication.RETAINED, Validity.ESTIMATED),
        _retention(Indication.RETAINED, window=SHORT),
        _retention(Indication.NOT_RETAINED, window=SHORT),
    ):
        assert classify_grasp('t1', [evidence]).label is OutcomeLabel.UNKNOWN
    nothing = classify_grasp('t1', [])
    assert nothing.label is OutcomeLabel.UNKNOWN
    assert 'no evidence about the object' in nothing.reason


def test_contradictions_are_unknown() -> None:
    outcome = classify_grasp(
        't1', [_retention(Indication.RETAINED), _retention(Indication.NOT_RETAINED, name='r2')]
    )
    assert outcome.label is OutcomeLabel.UNKNOWN and 'contradictory' in outcome.reason
    with_closure = classify_grasp('t1', [_retention(Indication.RETAINED), _aperture(0.0)])
    assert with_closure.label is OutcomeLabel.UNKNOWN


def test_evaluator_evidence_is_refused() -> None:
    truth = _retention(Indication.RETAINED, source=EvidenceSource.EVALUATOR)
    with pytest.raises(EvaluatorEvidenceError, match='never used'):
        classify_grasp('t1', [truth])


def test_settings_are_validated() -> None:
    with pytest.raises(ValueError, match='finite and positive'):
        ClassifierSettings(min_window_s=0.0)
    strict = ClassifierSettings(min_window_s=2.0)
    assert classify_grasp('t1', [_retention(Indication.RETAINED)], strict).label is (
        OutcomeLabel.UNKNOWN
    )

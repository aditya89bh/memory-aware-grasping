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
Classify the physical outcome of a grasp from application evidence.

Rules (``RULE_VERSION``), applied in order:

1. Evaluator evidence (simulator ground truth) is refused: the application
   classifier never consumes it (``EvaluatorEvidenceError``).
2. Contradictory usable evidence (one item indicates the object is
   retained, another that it is not) -> UNKNOWN.
3. SUCCESS needs *measured* evidence of retention from an independent
   source (a retention sensor) covering at least ``min_window_s``.
4. FAILURE needs *measured* evidence of non-retention covering at least
   ``min_window_s``: either from an independent source, or the fingers
   measured fully closed (aperture <= ``empty_aperture_m``) throughout the
   window, i.e. closed on nothing.
5. Otherwise UNKNOWN, with the reason. In particular: command completion,
   ``reached_goal`` and ``stalled`` never establish success; cancellation,
   timeout or rejection never establish failure; estimated, stale, missing
   or invalid readings are insufficient; absence of failure evidence is not
   success.

With the current simulation the application has no retention sensor, so
SUCCESS is not reachable and most outcomes are UNKNOWN. That is expected;
the independent evaluator (separate records, joined by trial id) measures
retention for experiments.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import math

from grasping_control.application.evidence import (
    Evidence,
    EvidenceSource,
    EvidenceType,
    Indication,
    RULE_VERSION,
    Validity,
)
from grasping_control.application.records import GraspOutcome, ObservationWindow, OutcomeLabel


class EvaluatorEvidenceError(ValueError):
    """Evaluator data was offered to the application classifier."""


@dataclass(frozen=True)
class ClassifierSettings:
    """Thresholds, fixed before any experiment."""

    min_window_s: float = 0.5  # evidence must cover at least this (monotonic s)
    empty_aperture_m: float = 0.002  # fingers closed on nothing at or below this

    def __post_init__(self) -> None:
        """Require finite, positive thresholds."""
        for name in ('min_window_s', 'empty_aperture_m'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be finite and positive, got {value}')


def classify_grasp(
    trial_id: str,
    evidence: Sequence[Evidence],
    settings: ClassifierSettings | None = None,
) -> GraspOutcome:
    """Return the outcome of ``trial_id`` from ``evidence`` (see the module rules)."""
    settings = settings or ClassifierSettings()
    evaluator = [e.evidence_id for e in evidence if e.source is EvidenceSource.EVALUATOR]
    if evaluator:
        raise EvaluatorEvidenceError(
            f'evaluator evidence {evaluator} is never used by the application classifier'
        )
    ids = tuple(e.evidence_id for e in evidence)
    window = _span(evidence)

    def outcome(label: OutcomeLabel, reason: str, used: Sequence[Evidence] = ()) -> GraspOutcome:
        if label is OutcomeLabel.UNKNOWN:
            return GraspOutcome(trial_id, label, reason, RULE_VERSION, ids, window)
        return GraspOutcome(
            trial_id, label, reason, RULE_VERSION, tuple(e.evidence_id for e in used), _span(used)
        )

    retained = [e for e in evidence if _indicates(e, Indication.RETAINED)]
    released = [e for e in evidence if _indicates(e, Indication.NOT_RETAINED)]
    empty = [e for e in evidence if _empty_closure(e, settings)]
    if retained and (released or empty):
        return outcome(OutcomeLabel.UNKNOWN, 'contradictory evidence about retention')
    sufficient = [e for e in retained if _sufficient(e, settings)]
    if sufficient:
        return outcome(
            OutcomeLabel.SUCCESS, 'measured retention evidence over the window', sufficient
        )
    failed = [e for e in released if _sufficient(e, settings)]
    if failed:
        return outcome(
            OutcomeLabel.FAILURE, 'measured non-retention evidence over the window', failed
        )
    if empty:
        return outcome(
            OutcomeLabel.FAILURE,
            f'fingers measured closed (aperture <= {settings.empty_aperture_m} m) '
            'throughout the window: nothing is between them',
            empty,
        )
    return outcome(OutcomeLabel.UNKNOWN, _why_unknown(evidence, retained + released, settings))


def _indicates(evidence: Evidence, indication: Indication) -> bool:
    return evidence.indication is indication and evidence.validity.usable


def _sufficient(evidence: Evidence, settings: ClassifierSettings) -> bool:
    return (
        evidence.validity is Validity.MEASURED
        and evidence.source is not EvidenceSource.GATEWAY_RESULT
        and evidence.window is not None
        and evidence.window.duration_s >= settings.min_window_s
    )


def _empty_closure(evidence: Evidence, settings: ClassifierSettings) -> bool:
    if evidence.evidence_type is not EvidenceType.APERTURE_SERIES:
        return False
    maximum = evidence.info.get('maximum')
    return (
        _sufficient(evidence, settings)
        and isinstance(maximum, float)
        and maximum <= settings.empty_aperture_m
    )


def _why_unknown(
    evidence: Sequence[Evidence], indicating: Sequence[Evidence], settings: ClassifierSettings
) -> str:
    reasons = []
    if indicating:
        reasons.append('retention evidence is estimated or covers less than the window')
    else:
        reasons.append('no evidence about the object is available to the application')
    apertures = [e for e in evidence if e.evidence_type is EvidenceType.APERTURE_SERIES]
    for aperture in apertures:
        if aperture.validity is Validity.ESTIMATED:
            reasons.append('aperture readings are estimates')
        elif not aperture.validity.usable:
            reasons.append(f'aperture readings are {aperture.validity.value}')
        elif aperture.window is None or aperture.window.duration_s < settings.min_window_s:
            reasons.append('aperture readings cover less than the window')
    commands = [e for e in evidence if e.evidence_type is EvidenceType.COMMAND_EXECUTION]
    if commands:
        reasons.append('command completion, reached or stalled do not establish an outcome')
    return '; '.join(dict.fromkeys(reasons))


def _span(evidence: Sequence[Evidence]) -> ObservationWindow | None:
    windows = [e.window for e in evidence if e.window is not None]
    if not windows:
        return None
    start = min((w.start for w in windows), key=lambda stamp: stamp.monotonic)
    end = max((w.end for w in windows), key=lambda stamp: stamp.monotonic)
    return ObservationWindow(start, end)

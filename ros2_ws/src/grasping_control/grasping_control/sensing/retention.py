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
Potential object loss and indirect post-load retention evidence (production).

Both rest on the fingers' stock position only (04A, section D and the slip
analysis). Neither is a confirmed physical outcome:

- **Potential object loss.** After the fingers have stopped on something
  (the ``reference`` position, for example the settled grasp), they move on
  in the closing direction by more than ``loss_motion``, close faster than
  ``loss_velocity`` for ``velocity_confirm_samples`` estimates, or reach the
  calibrated closed stop. Fingers that closed onto nothing lost what they
  held, or what they held deformed or rolled away: the evidence cannot
  separate these. On development data every loss was seen this way within
  0.05-0.18 s with no false alarm (thresholds in sample; to verify on other
  data).
- **Indirect retention evidence after the load test.** Valid observations
  over the post-load window, no potential loss, and fingers short of the
  closed stop at its end: ``CONSISTENT_WITH_RETENTION``. It is **not**
  confirmed retention: position cannot see how far the object moved in the
  hand (04A: a cylinder displaced 56 mm still reads as held), and nothing
  observed before the load predicts its outcome.

Invalid readings are never physical evidence. An out-of-range Franka
finger (the soft limit in the model) is ``UNKNOWN``, not a loss, unless
valid samples showed the loss before it. When the evidence is insufficient
(no load declared, any invalid observation in the window, no valid sample)
the result is ``UNKNOWN``; nothing here maps to SUCCESS or FAILURE.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum
import math

from grasping_control.sensing.calibration import SensingCalibration
from grasping_control.sensing.observations import PositionObservation
from grasping_control.sensing.velocity import VelocityEstimate, VelocityStatus


@dataclass(frozen=True)
class LossConfig:
    """Potential-loss thresholds, in the gripper's native position unit."""

    loss_motion: float  # closing motion since the reference
    loss_velocity: float  # closing speed
    velocity_confirm_samples: int = 2

    def __post_init__(self) -> None:
        """Reject unusable thresholds."""
        for name in ('loss_motion', 'loss_velocity'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be finite and positive, got {value}')
        if self.velocity_confirm_samples < 1:
            raise ValueError('velocity_confirm_samples must be at least 1')


# Between the largest change of a stable grasp and the smallest of a loss
# on the 04A development data (results/adaptive_sensing/slip_detection.json):
# Franka 0.48 mm and 0.019 m/s vs 23.6 mm and 0.94 m/s per finger;
# Robotiq 0.023 rad and 0.029 rad/s vs 0.20 rad and 1.28 rad/s.
DEFAULT_LOSS = {
    'franka_hand': LossConfig(loss_motion=0.005, loss_velocity=0.2),
    'robotiq_2f85': LossConfig(loss_motion=0.1, loss_velocity=0.5),
}


class LossState(Enum):
    """What the latest observation supports about object loss."""

    NOT_INDICATED = 'not_indicated'  # no sign of loss (not confirmed retention)
    POTENTIAL_LOSS = 'potential_loss'
    INDETERMINATE = 'indeterminate'  # the observation does not allow a conclusion


class LossIndicator(Enum):
    """Which rule indicated potential loss."""

    CLOSING_MOTION = 'closing_motion'
    CLOSING_VELOCITY = 'closing_velocity'
    CLOSED_STOP = 'closed_stop'


@dataclass(frozen=True)
class LossAssessment:
    """The loss state at one observation."""

    stamp: float | None
    state: LossState
    reason: str
    closing_motion: float | None = None  # since the reference, in the closing direction
    indicator: LossIndicator | None = None
    first_loss_stamp: float | None = None

    def to_dict(self) -> dict[str, object]:
        """Return a JSON-compatible record."""
        return {
            'stamp': self.stamp,
            'state': self.state.value,
            'reason': self.reason,
            'closing_motion': self.closing_motion,
            'indicator': None if self.indicator is None else self.indicator.value,
            'first_loss_stamp': self.first_loss_stamp,
        }


class LossMonitor:
    """Potential object loss after the fingers stopped at ``reference``."""

    def __init__(
        self, calibration: SensingCalibration, reference: float, config: LossConfig
    ) -> None:
        """Watch for closing motion beyond ``reference`` (a valid position)."""
        if not math.isfinite(reference):
            raise ValueError('the reference position must be finite')
        self.calibration = calibration
        self.reference = reference
        self.config = config
        # Fingers that stopped at the closed stop (a small object pinched
        # there) cannot reach it again: the stop rule says nothing then.
        self.reference_at_stop = calibration.at_closed_stop(reference)
        self._fast = 0
        self._first: tuple[float, LossIndicator] | None = None

    @property
    def first_loss(self) -> tuple[float, LossIndicator] | None:
        """Return the stamp and rule of the first potential loss, if any."""
        return self._first

    def update(
        self, observation: PositionObservation, velocity: VelocityEstimate | None = None
    ) -> LossAssessment:
        """Add an observation (and its velocity estimate); return the assessment."""
        stamp = observation.stamp
        position = observation.value
        if position is None or stamp is None:
            self._fast = 0
            reason = (
                f'position {observation.status.value}: {observation.reason}'.rstrip(': ')
                + '; an invalid reading is not evidence of a physical failure'
            )
            return self._assess(stamp, LossState.INDETERMINATE, reason)
        motion = self.calibration.closing(position - self.reference)
        indicator = self._indicator(position, motion, velocity)
        if indicator is not None:
            if self._first is None:
                self._first = (stamp, indicator)
            reason = (
                f'{indicator.value}: the fingers closed {motion:.4g} {self.calibration.unit} '
                'past where they had stopped; the object may be lost, deformed or moved'
            )
            return self._assess(stamp, LossState.POTENTIAL_LOSS, reason, motion, indicator)
        return self._assess(
            stamp, LossState.NOT_INDICATED, 'no closing motion beyond the thresholds', motion
        )

    def _indicator(
        self, position: float, motion: float, velocity: VelocityEstimate | None
    ) -> LossIndicator | None:
        if not self.reference_at_stop and self.calibration.at_closed_stop(position):
            return LossIndicator.CLOSED_STOP
        if motion > self.config.loss_motion:
            return LossIndicator.CLOSING_MOTION
        if velocity is None:
            return None
        if velocity.status in (VelocityStatus.GAP, VelocityStatus.INVALID_INPUT):
            self._fast = 0
        if velocity.value is None:
            return None
        # Closing fast *past* the reference: fingers springing back after a
        # load pushed them open are not a loss.
        if motion > 0.0 and self.calibration.closing(velocity.value) > self.config.loss_velocity:
            self._fast += 1
        else:
            self._fast = 0
        if self._fast >= self.config.velocity_confirm_samples:
            return LossIndicator.CLOSING_VELOCITY
        return None

    def _assess(
        self,
        stamp: float | None,
        state: LossState,
        reason: str,
        motion: float | None = None,
        indicator: LossIndicator | None = None,
    ) -> LossAssessment:
        first = self._first
        return LossAssessment(
            stamp, state, reason, motion, indicator, None if first is None else first[0]
        )


class RetentionEvidence(Enum):
    """Indirect, position-based evidence after a load test: never a confirmed outcome."""

    CONSISTENT_WITH_RETENTION = 'consistent_with_retention'
    CONSISTENT_WITH_LOSS = 'consistent_with_loss'
    UNKNOWN = 'unknown'


@dataclass(frozen=True)
class RetentionAssessment:
    """Retention evidence with what it rests on."""

    evidence: RetentionEvidence
    reason: str
    basis_stamp: float | None = None  # the observation the verdict rests on
    basis_position: float | None = None
    observations: int = 0  # in the post-load window
    invalid_observations: int = 0
    potential_loss_stamp: float | None = None
    indirect: bool = True  # always: position only, no object measurement
    confirmed: bool = False  # always: never a confirmed physical outcome

    def __post_init__(self) -> None:
        """Keep the evidence indirect and unconfirmed."""
        if not self.indirect or self.confirmed:
            raise ValueError('retention evidence from position is indirect and unconfirmed')

    def to_dict(self) -> dict[str, object]:
        """Return a JSON-compatible record."""
        return {
            'evidence': self.evidence.value,
            'reason': self.reason,
            'basis_stamp': self.basis_stamp,
            'basis_position': self.basis_position,
            'observations': self.observations,
            'invalid_observations': self.invalid_observations,
            'potential_loss_stamp': self.potential_loss_stamp,
            'indirect': self.indirect,
            'confirmed': self.confirmed,
        }


def post_load_retention(
    calibration: SensingCalibration,
    window: Sequence[PositionObservation],
    load_declared: bool,
    potential_loss_stamp: float | None = None,
) -> RetentionAssessment:
    """
    Return the indirect retention evidence over the post-load ``window``.

    ``window``: the observations from the end of the declared load test to
    the decision time. ``load_declared``: the task declared that a load
    test was applied (the application does not measure it).
    ``potential_loss_stamp``: the first potential loss a LossMonitor
    reported since the grasp, if any.
    """
    invalid = sum(1 for o in window if not o.valid)
    count = len(window)
    if potential_loss_stamp is not None:
        return RetentionAssessment(
            RetentionEvidence.CONSISTENT_WITH_LOSS,
            'potential object loss indicated by valid observations',
            potential_loss_stamp,
            None,
            count,
            invalid,
            potential_loss_stamp,
        )
    if not load_declared:
        return RetentionAssessment(
            RetentionEvidence.UNKNOWN,
            'no load test declared: fingers short of the stop before a load are not '
            'retention evidence',
            observations=count,
            invalid_observations=invalid,
        )
    if count == 0:
        return RetentionAssessment(RetentionEvidence.UNKNOWN, 'no observation after the load test')
    if invalid:
        worst = next(o for o in window if not o.valid)
        return RetentionAssessment(
            RetentionEvidence.UNKNOWN,
            f'{invalid} of {count} post-load observations not valid '
            f'(first: {worst.status.value}); an invalid reading is not evidence of a physical '
            'failure',
            worst.stamp,
            worst.raw,
            count,
            invalid,
        )
    last = window[-1]
    assert last.value is not None  # valid
    if calibration.at_closed_stop(last.value):
        return RetentionAssessment(
            RetentionEvidence.CONSISTENT_WITH_LOSS,
            'fingers at the calibrated closed stop after the load test',
            last.stamp,
            last.value,
            count,
            0,
        )
    return RetentionAssessment(
        RetentionEvidence.CONSISTENT_WITH_RETENTION,
        'fingers short of the calibrated closed stop after the load test, observations valid; '
        'indirect: object displacement in the hand is not observed',
        last.stamp,
        last.value,
        count,
        0,
    )

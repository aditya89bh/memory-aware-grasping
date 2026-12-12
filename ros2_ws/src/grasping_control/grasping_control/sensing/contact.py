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
Potential-contact detection from finger motion and the issued command (production).

The detector of the 04A recommendation: the fingers of a closing command
are *potentially* in contact with an object when, short of the commanded
target and short of the calibrated closed stop,

- they have stalled: moved by at most ``stall_motion_tolerance`` over the
  last ``stall_window_s`` (50 ms), after having moved toward the target
  since the command (drift away from the target, such as fingers still
  settling open, does not count); or
- their finite-difference closing velocity has dropped below
  ``velocity_drop_fraction`` of the command's reference speed for
  ``velocity_confirm_samples`` consecutive estimates, after having
  exceeded it.

What it does not conclude:

- **A stall is not an object.** A jam, a very soft object or an object
  thinner than the stop tolerance look the same; the state is
  ``POTENTIAL_CONTACT``, never "object grasped".
- At the calibrated closed stop the fingers are against their stop (or
  each other): ``AT_CLOSED_STOP``, a mechanical stop, no object evidence.
  Without this gate an empty Robotiq closure (stopped at 0.789 rad,
  commanded to 0.8 rad) reads as contact (04A).
- At the commanded target the motion simply ended: ``AT_TARGET``.
- Invalid, stale or out-of-range positions give ``INDETERMINATE``: no
  conclusion about the gripper or the object.
- Opening commands are not assessed: ``UNSUPPORTED``.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
import math

from grasping_control.sensing.calibration import SensingCalibration
from grasping_control.sensing.observations import PositionObservation
from grasping_control.sensing.velocity import VelocityEstimate, VelocityStatus

EPSILON_S = 1e-9


class ContactState(Enum):
    """What the latest observation supports about contact."""

    NOT_MOVING_YET = 'not_moving_yet'  # no motion since the command
    FREE_MOTION = 'free_motion'
    POTENTIAL_CONTACT = 'potential_contact'  # stopped short: an object, a jam or soft contact
    AT_CLOSED_STOP = 'at_closed_stop'  # a mechanical stop: no object evidence
    AT_TARGET = 'at_target'  # the commanded position was reached
    INDETERMINATE = 'indeterminate'  # the observation does not allow a conclusion
    UNSUPPORTED = 'unsupported'  # not a closing command


class ContactDetector(Enum):
    """Which rule found potential contact."""

    STALL = 'stall'
    VELOCITY_DROP = 'velocity_drop'


@dataclass(frozen=True)
class ContactConfig:
    """Contact-detection thresholds, in the gripper's native position unit."""

    stall_motion_tolerance: float  # largest motion over the stall window that is a stall
    target_tolerance: float  # within this of the target, the motion ended
    stall_window_s: float = 0.05
    velocity_drop_fraction: float = 0.5  # of the reference speed
    velocity_confirm_samples: int = 2  # consecutive low estimates

    def __post_init__(self) -> None:
        """Reject unusable thresholds."""
        for name in ('stall_motion_tolerance', 'target_tolerance', 'stall_window_s'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be finite and positive, got {value}')
        if not 0.0 < self.velocity_drop_fraction < 1.0:
            raise ValueError('velocity_drop_fraction must be within (0, 1)')
        if self.velocity_confirm_samples < 1:
            raise ValueError('velocity_confirm_samples must be at least 1')


# The 04A detector parameters (results/adaptive_sensing/contact_detection.json):
# the gateway's stall velocity times the 50 ms window, and its goal tolerance.
DEFAULT_CONTACT = {
    'franka_hand': ContactConfig(stall_motion_tolerance=0.001 * 0.05, target_tolerance=0.002),
    'robotiq_2f85': ContactConfig(stall_motion_tolerance=0.05 * 0.05, target_tolerance=0.01),
}


@dataclass(frozen=True)
class ClosingCommand:
    """The motion command as the application issued it, in native units."""

    start: float  # measured position when commanded
    target: float
    speed: float  # reference speed, positive
    stamp: float | None = None  # simulation time when commanded (None: unknown)

    def __post_init__(self) -> None:
        """Require finite values and a positive speed."""
        for name in ('start', 'target', 'speed'):
            if not math.isfinite(getattr(self, name)):
                raise ValueError(f'{name} must be finite')
        if self.speed <= 0.0:
            raise ValueError('speed must be positive')


@dataclass(frozen=True)
class ContactAssessment:
    """The contact state at one observation, with the values it rests on."""

    stamp: float | None
    state: ContactState
    reason: str
    position: float | None = None
    velocity: float | None = None
    remaining_to_target: float | None = None  # in the closing direction
    to_closed_stop: float | None = None  # in the closing direction
    detector: ContactDetector | None = None  # the rule that fired at this sample
    first_contact_stamp: float | None = None  # first potential contact of this command
    first_detector: ContactDetector | None = None

    @property
    def potential_contact(self) -> bool:
        """Return whether this sample is a potential contact."""
        return self.state is ContactState.POTENTIAL_CONTACT

    def to_dict(self) -> dict[str, object]:
        """Return a JSON-compatible record."""
        return {
            'stamp': self.stamp,
            'state': self.state.value,
            'reason': self.reason,
            'position': self.position,
            'velocity': self.velocity,
            'remaining_to_target': self.remaining_to_target,
            'to_closed_stop': self.to_closed_stop,
            'detector': None if self.detector is None else self.detector.value,
            'first_contact_stamp': self.first_contact_stamp,
            'first_detector': None if self.first_detector is None else self.first_detector.value,
        }


class ContactMonitor:
    """Potential-contact detection for one closing command."""

    def __init__(
        self, calibration: SensingCalibration, command: ClosingCommand, config: ContactConfig
    ) -> None:
        """Watch ``command``'s motion."""
        self.calibration = calibration
        self.command = command
        self.config = config
        self._samples: deque[tuple[float, float]] = deque()
        self._moved = False
        self._armed = False
        self._low = 0
        self._first: tuple[float, ContactDetector] | None = None

    @property
    def closing(self) -> bool:
        """Return whether the command closes the gripper."""
        return self.calibration.closing(self.command.target - self.command.start) > 0.0

    @property
    def first_contact(self) -> tuple[float, ContactDetector] | None:
        """Return the stamp and rule of the first potential contact, if any."""
        return self._first

    def update(
        self, observation: PositionObservation, velocity: VelocityEstimate | None = None
    ) -> ContactAssessment:
        """Add an observation (and the velocity estimate at it); return the assessment."""
        stamp = observation.stamp
        if not self.closing:
            return self._assess(stamp, ContactState.UNSUPPORTED, 'not a closing command')
        position = observation.value
        if position is None or stamp is None:
            # Do not bridge a stall window or a velocity drop across invalid data.
            self._samples.clear()
            self._low = 0
            reason = f'position {observation.status.value}: {observation.reason}'.rstrip(': ')
            return self._assess(stamp, ContactState.INDETERMINATE, reason)
        value = self._velocity(velocity)
        if self._samples and stamp <= self._samples[-1][0]:
            return self._assess(
                stamp, ContactState.INDETERMINATE, 'not newer than the last sample', position
            )
        self._samples.append((stamp, position))
        while self._samples[0][0] < stamp - self.config.stall_window_s - EPSILON_S:
            self._samples.popleft()
        # Moved: toward the target by more than the stall tolerance. Drift the
        # other way (fingers still settling open after an earlier command)
        # is not closing motion, so its end is not a stall.
        if (
            self.calibration.closing(position - self.command.start)
            > self.config.stall_motion_tolerance
        ):
            self._moved = True
        remaining = self.calibration.closing(self.command.target - position)
        to_stop = self.calibration.to_closed_stop(position)
        values = (position, value, remaining, to_stop)
        if self.calibration.at_closed_stop(position):
            self._low = 0
            reason = (
                f'within {self.calibration.closed_stop_tolerance} {self.calibration.unit} of the '
                f'calibrated closed stop {self.calibration.closed_stop}: a mechanical stop, '
                'no object evidence'
            )
            return self._assess(stamp, ContactState.AT_CLOSED_STOP, reason, *values)
        if remaining <= self.config.target_tolerance:
            return self._assess(stamp, ContactState.AT_TARGET, 'at the commanded target', *values)
        detector = self._stall(stamp) or self._drop(value)
        if detector is not None:
            if self._first is None:
                self._first = (stamp, detector)
            reason = (
                f'{detector.value} short of the target ({remaining:.4g} {self.calibration.unit}) '
                'and of the closed stop: an object, a jam or soft contact'
            )
            return self._assess(
                stamp, ContactState.POTENTIAL_CONTACT, reason, *values, detector=detector
            )
        if not self._moved:
            return self._assess(
                stamp, ContactState.NOT_MOVING_YET, 'no closing motion since the command', *values
            )
        return self._assess(stamp, ContactState.FREE_MOTION, 'moving', *values)

    def _velocity(self, velocity: VelocityEstimate | None) -> float | None:
        if velocity is None:
            return None
        if velocity.status in (VelocityStatus.GAP, VelocityStatus.INVALID_INPUT):
            self._low = 0
        return velocity.value

    def _stall(self, stamp: float) -> ContactDetector | None:
        if not self._moved:
            return None
        if self._samples[0][0] > stamp - self.config.stall_window_s + EPSILON_S:
            return None  # the window is not covered yet
        positions = [p for _, p in self._samples]
        if max(positions) - min(positions) > self.config.stall_motion_tolerance:
            return None
        return ContactDetector.STALL

    def _drop(self, velocity: float | None) -> ContactDetector | None:
        if velocity is None:
            return None
        closing = self.calibration.closing(velocity)
        if closing > self.config.velocity_drop_fraction * self.command.speed:
            self._armed = True
            self._low = 0
            return None
        if not self._armed:
            return None
        self._low += 1
        if self._low < self.config.velocity_confirm_samples:
            return None
        return ContactDetector.VELOCITY_DROP

    def _assess(
        self,
        stamp: float | None,
        state: ContactState,
        reason: str,
        position: float | None = None,
        velocity: float | None = None,
        remaining: float | None = None,
        to_stop: float | None = None,
        detector: ContactDetector | None = None,
    ) -> ContactAssessment:
        first = self._first
        return ContactAssessment(
            stamp,
            state,
            reason,
            position,
            velocity,
            remaining,
            to_stop,
            detector,
            None if first is None else first[0],
            None if first is None else first[1],
        )

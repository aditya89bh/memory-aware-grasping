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
Adapter for the simulated Robotiq 2F-85.

Native interface (gateway): ``left_driver_joint``, the driver (knuckle)
angle in rad (0 open), a driver speed limit in rad/s and a limit on the
simulated actuator torque in N*m. The gripper reports this one angle, as
the real gripper reports one position. The opening between the pads is not
measured: it is estimated from the angle with an offline calibration.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from grasping_control.adapters.common import (
    AdapterError,
    CommandRejectedError,
    DEFAULT_MAX_AGE,
    GripperAdapter,
    JointSample,
    NativeCommand,
    Reading,
    ReadingStatus,
    SampleState,
)
from grasping_control.capabilities import GripperCapabilities
from grasping_control.limits import Range
from grasping_control.units import finite, PiecewiseLinear, UnitError
from grasping_control.validation import ErrorCode, ValidationError
import yaml

CALIBRATION_FILE = 'robotiq_2f85_aperture.yaml'
# A driver reading this far below 0 rad is the open stop: with force_pid the
# open driver presses into its joint limit and was seen from 1e-4 to 1.6e-3
# rad below it. 5e-3 rad is 0.46 mm of opening on the calibration.
OPEN_STOP_TOLERANCE = 5e-3  # rad


def default_calibration_path() -> Path:
    """Return the installed aperture calibration."""
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory('grasping_control'))
    return share / 'config' / CALIBRATION_FILE


class CalibrationError(ValueError):
    """The aperture calibration is invalid."""


@dataclass(frozen=True)
class ApertureCalibration:
    """
    Driver angle to pad opening, calibrated offline in free motion.

    The opening decreases strictly from open (0 rad) to the pads touching
    each other (opening 0). During contact the adaptive fingers tilt, and
    the opening at a given angle differs from free motion (by up to about
    2 mm for the test objects): the mapping is then an estimate, not a
    measurement. It is computed offline from the model; no simulator
    geometry is read at run time.
    """

    joint: str
    mapping: PiecewiseLinear  # rad -> m, decreasing

    @classmethod
    def from_data(cls, data: object) -> ApertureCalibration:
        """Validate and build a calibration from its file content."""
        if not isinstance(data, dict):
            raise CalibrationError('expected a mapping')
        if data.get('input_unit') != 'rad' or data.get('output_unit') != 'm':
            raise CalibrationError('expected a mapping from rad to m')
        joint = data.get('joint')
        if not isinstance(joint, str) or not joint:
            raise CalibrationError('needs the joint name')
        angles, openings = data.get('driver_angle'), data.get('opening')
        if not isinstance(angles, list) or not isinstance(openings, list):
            raise CalibrationError('needs lists driver_angle and opening')
        try:
            mapping = PiecewiseLinear.from_points(angles, openings)
        except UnitError as error:
            raise CalibrationError(str(error)) from None
        if mapping.increasing:
            raise CalibrationError('the opening must decrease as the driver angle increases')
        if mapping.inputs[0] != 0.0 or mapping.outputs[-1] != 0.0:
            raise CalibrationError('must span from 0 rad (open) to the pads touching (0 m)')
        return cls(joint, mapping)

    @classmethod
    def load(cls, path: Path | None = None) -> ApertureCalibration:
        """Load a calibration file (default: the installed one)."""
        with (path or default_calibration_path()).open(encoding='utf-8') as stream:
            return cls.from_data(yaml.safe_load(stream))

    @property
    def closed_angle(self) -> float:
        """Return the driver angle at which the pads touch (rad)."""
        return self.mapping.inputs[-1]

    @property
    def max_opening(self) -> float:
        """Return the opening in m at 0 rad."""
        return self.mapping.outputs[0]

    def opening(self, driver_angle: float) -> float:
        """Return the opening in m at ``driver_angle`` (rad, within the calibration)."""
        return self.mapping.forward(driver_angle)

    def driver_angle(self, opening: float) -> float:
        """Return the driver angle in rad giving ``opening`` (m, within the calibration)."""
        return self.mapping.inverse(opening)


class RobotiqAdapter(GripperAdapter):
    """Translation between application quantities and the Robotiq 2F-85."""

    GRIPPER_ID = 'robotiq_2f85'
    # The open stop settles up to 1.6e-3 rad below 0; closing on nothing at
    # the 5 N*m maximum the linkage stops the driver at 0.789 rad, inside
    # the 0.8 rad range. Beyond 5e-3 rad outside the range the reading is
    # not a resting joint.
    POSITION_STOP_TOLERANCE = OPEN_STOP_TOLERANCE  # rad

    @classmethod
    def with_calibration(
        cls, capabilities: GripperCapabilities, path: Path | None = None
    ) -> RobotiqAdapter:
        """Return the adapter with the calibration at ``path`` (default: installed)."""
        return cls(capabilities, ApertureCalibration.load(path))

    def __init__(
        self,
        capabilities: GripperCapabilities,
        calibration: ApertureCalibration | None = None,
        max_age: float = DEFAULT_MAX_AGE,
    ) -> None:
        """Bind the adapter to a Robotiq profile and, optionally, an aperture calibration."""
        super().__init__(capabilities, max_age)
        if calibration is not None and calibration.joint != self.joint:
            raise AdapterError(f'the calibration is for {calibration.joint}, not {self.joint}')
        self.calibration = calibration

    def translated_limits(self) -> dict[str, Range]:
        """Pad opening: the calibrated range (none without a calibration)."""
        if self.calibration is None:
            return {}
        return {'aperture': Range(0.0, self.calibration.max_opening, 'm')}

    def command(
        self,
        aperture: float,
        driver_speed: float | None = None,
        actuator_torque: float | None = None,
    ) -> NativeCommand:
        """
        Translate an opening between the pads (m) into a driver angle command.

        Uses the free-motion calibration: on an object the fingers stop
        where they meet it, whatever the commanded opening. There is no
        opening speed: the angle-to-opening relation is not linear, so only
        the driver speed (rad/s) is accepted. ``actuator_torque`` (N*m) is
        the simulated actuator's limit, not a pad force or a motor current.
        """
        if self.calibration is None:
            raise AdapterError('no aperture calibration loaded: use native()')
        opening = finite(aperture, 'aperture')
        widest = self.calibration.max_opening
        if not 0.0 <= opening <= widest:
            message = f'{opening} is outside [0.0, {widest}] m (the calibrated opening)'
            error = ValidationError(ErrorCode.OUT_OF_RANGE, 'aperture', message)
            raise CommandRejectedError((error,))
        return self.native(self.calibration.driver_angle(opening), driver_speed, actuator_torque)

    def native_command(
        self, aperture: float, speed: float | None = None, effort: float | None = None
    ) -> NativeCommand:
        """
        Return the checked native command for the common application interface.

        ``aperture``: pad opening in m, translated with the free-motion
        calibration (``command``). ``speed``: the driver reference speed in
        rad/s and ``effort``: the actuator torque limit in N*m, unchanged.
        No opening speed and no pad force are implied.
        """
        return self.command(aperture, speed, effort)

    def native(
        self,
        driver_position: float,
        driver_speed: float | None = None,
        actuator_torque: float | None = None,
    ) -> NativeCommand:
        """
        Return a command in native units.

        ``driver_position`` in rad, ``driver_speed`` in rad/s (the driver
        angle's rate, not an opening speed), ``actuator_torque`` in N*m (the
        simulated actuator's torque limit: neither a pad force nor a motor
        current).
        """
        return self.checked(
            NativeCommand(
                self.joint,
                finite(driver_position, 'driver position'),
                None if driver_speed is None else finite(driver_speed, 'driver speed'),
                None if actuator_torque is None else finite(actuator_torque, 'actuator torque'),
            )
        )

    def _observed(self, sample: JointSample | None, state: SampleState) -> dict[str, Reading]:
        """Driver angle, measured; the opening, estimated from it."""
        driver = self.joint_reading(sample, state, self.joint, 'rad')
        return {'position': driver, 'aperture': self._aperture(driver)}

    def _aperture(self, driver: Reading) -> Reading:
        if self.calibration is None:
            return Reading(ReadingStatus.UNAVAILABLE, 'm', reason='no aperture calibration loaded')
        if driver.status is ReadingStatus.OUT_OF_RANGE:
            reason = f'no opening for an out-of-range driver angle ({driver.reason})'
            return Reading(ReadingStatus.INVALID, 'm', reason=reason)
        if driver.value is None:
            return Reading(driver.status, 'm', reason=driver.reason)
        # A stale angle gives a stale estimate; a current one an estimate.
        stale = driver.status is ReadingStatus.STALE
        status = ReadingStatus.STALE if stale else ReadingStatus.ESTIMATED
        if driver.value < 0.0:
            # The open stop: the position controller settles a hair below 0 rad.
            reason = f'at the open stop (driver {driver.value:.2e} rad)'
            opening = self.calibration.max_opening
            return Reading(status, 'm', opening, _join(driver.reason, reason, ESTIMATE_NOTE))
        if driver.value > self.calibration.closed_angle:
            # Physically meaningful: the pads touch, the opening is 0. How far
            # the driver went past that (the squeeze) is not an opening; it is
            # kept in the driver reading and stated here, not hidden.
            past = driver.value - self.calibration.closed_angle
            reason = (
                f'pads against each other: driver {past:.4f} rad past the calibrated '
                f'contact angle {self.calibration.closed_angle} rad'
            )
            return Reading(status, 'm', 0.0, _join(driver.reason, reason))
        opening = self.calibration.opening(driver.value)
        return Reading(status, 'm', opening, _join(driver.reason, ESTIMATE_NOTE))


ESTIMATE_NOTE = 'free-motion calibration; not exact while the fingers touch an object'


def _join(*reasons: str) -> str:
    return '; '.join(reason for reason in reasons if reason)

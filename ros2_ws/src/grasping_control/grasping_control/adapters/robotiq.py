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

from grasping_control.adapters.common import (
    DEFAULT_MAX_AGE,
    GripperAdapter,
    JointSample,
    NativeCommand,
    Reading,
    ReadingStatus,
    SampleState,
)
from grasping_control.capabilities import GripperCapabilities
from grasping_control.units import finite


class RobotiqAdapter(GripperAdapter):
    """Translation between application quantities and the Robotiq 2F-85."""

    GRIPPER_ID = 'robotiq_2f85'

    def __init__(
        self, capabilities: GripperCapabilities, max_age: float = DEFAULT_MAX_AGE
    ) -> None:
        """Bind the adapter to a Robotiq profile."""
        super().__init__(capabilities, max_age)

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
        return NativeCommand(
            self.joint,
            finite(driver_position, 'driver position'),
            None if driver_speed is None else finite(driver_speed, 'driver speed'),
            None if actuator_torque is None else finite(actuator_torque, 'actuator torque'),
        )

    def _observed(self, sample: JointSample | None, state: SampleState) -> dict[str, Reading]:
        """Driver angle, measured; the aperture needs a calibration."""
        driver = self.joint_reading(sample, state, self.joint, 'rad')
        aperture = Reading(ReadingStatus.UNAVAILABLE, 'm', reason='no aperture calibration loaded')
        return {'position': driver, 'aperture': aperture}

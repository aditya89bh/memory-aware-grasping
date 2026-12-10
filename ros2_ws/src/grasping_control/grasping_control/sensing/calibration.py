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
Per-gripper sensing calibration (config/adaptive_sensing.yaml).

Calibration constants measured once (04A), never read from the simulator
at run time: the observed joint, its unit, the closing direction and the
calibrated closed stop used to gate contact and to judge retention.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import math
from pathlib import Path

import yaml

CALIBRATION_FILE = 'adaptive_sensing.yaml'
CALIBRATION_VERSION = 'sensing-calibration-v1'


class CalibrationError(ValueError):
    """The sensing calibration is missing or malformed."""


@dataclass(frozen=True)
class SensingCalibration:
    """The calibration of one gripper's observed position."""

    gripper_id: str
    joint: str
    unit: str
    closing_sign: float  # +1 if closing increases the position, -1 otherwise
    closed_stop: float
    closed_stop_tolerance: float
    open_stop: float
    mechanical_stop: float | None = None
    provenance: str = ''
    version: str = CALIBRATION_VERSION

    def __post_init__(self) -> None:
        """Reject an unusable calibration."""
        if self.closing_sign not in (-1.0, 1.0):
            raise CalibrationError(f'{self.gripper_id}: closing_sign must be +1 or -1')
        for name in ('closed_stop', 'closed_stop_tolerance', 'open_stop'):
            if not math.isfinite(getattr(self, name)):
                raise CalibrationError(f'{self.gripper_id}: {name} must be finite')
        if self.closed_stop_tolerance < 0.0:
            raise CalibrationError(f'{self.gripper_id}: closed_stop_tolerance must be >= 0')
        if (self.closed_stop - self.open_stop) * self.closing_sign <= 0.0:
            raise CalibrationError(
                f'{self.gripper_id}: the closed stop must lie in the closing direction'
            )

    def closing(self, change: float) -> float:
        """Return a position change expressed in the closing direction."""
        return change * self.closing_sign

    def to_closed_stop(self, position: float) -> float:
        """Return how far ``position`` still is from the closed stop, in the closing direction."""
        return (self.closed_stop - position) * self.closing_sign

    def at_closed_stop(self, position: float) -> bool:
        """Return whether ``position`` is within the tolerance of the closed stop, or past it."""
        return self.to_closed_stop(position) <= self.closed_stop_tolerance


def parse_calibrations(data: object) -> dict[str, SensingCalibration]:
    """Return the calibrations of a parsed config/adaptive_sensing.yaml."""
    if not isinstance(data, Mapping):
        raise CalibrationError('the sensing calibration must be a mapping')
    version = data.get('version')
    if version != CALIBRATION_VERSION:
        raise CalibrationError(
            f'unsupported sensing calibration version {version!r} (expected {CALIBRATION_VERSION})'
        )
    grippers = data.get('grippers')
    if not isinstance(grippers, Mapping) or not grippers:
        raise CalibrationError('the sensing calibration lists no grippers')
    result = {}
    for gripper_id, entry in grippers.items():
        if not isinstance(entry, Mapping):
            raise CalibrationError(f'{gripper_id}: entry must be a mapping')
        try:
            mechanical = entry.get('mechanical_stop')
            result[str(gripper_id)] = SensingCalibration(
                str(gripper_id),
                str(entry['joint']),
                str(entry['unit']),
                float(entry['closing_sign']),
                float(entry['closed_stop']),
                float(entry['closed_stop_tolerance']),
                float(entry['open_stop']),
                None if mechanical is None else float(mechanical),
                str(entry.get('provenance', '')),
                str(version),
            )
        except (KeyError, TypeError, ValueError) as error:
            if isinstance(error, CalibrationError):
                raise
            raise CalibrationError(f'{gripper_id}: {error!r}') from error
    return result


def load_calibrations(path: Path | None = None) -> dict[str, SensingCalibration]:
    """Return the calibrations of ``path`` (default: the installed config)."""
    with (path or _default_path()).open(encoding='utf-8') as stream:
        return parse_calibrations(yaml.safe_load(stream))


def _default_path() -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('grasping_control')) / 'config' / CALIBRATION_FILE

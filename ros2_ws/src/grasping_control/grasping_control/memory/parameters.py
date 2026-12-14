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
Recommendable grasp parameters and the frozen adaptive baseline (05A C14, C17).

A ``ParameterTuple`` is one combination of initial grasp parameters in the
gripper's native units, as a past trial actually ran it (its experience's
``initial_parameters``) or as the frozen adaptive configuration states it
(``Baseline``):

- ``open_aperture_m``: the opening before closing (for the declared
  category);
- ``approach_speed`` and ``approach_until_margin_m``: the free-motion
  closing speed and how far it extends;
- ``contact_speed``: the closing speed up to contact;
- ``initial_effort``: the effort limit up to contact;
- ``hold_effort``: the target holding effort once settled.

Values are never converted: a tuple carries its effort and speed units,
and tuples in other units are not comparable.

The memory package does not import the controllers: the frozen adaptive
configuration is read through the structural ``FrozenConfig`` protocol
(the application's AdaptiveConfig satisfies it), so the baseline is the
configuration the controller itself runs.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Protocol

from grasping_control.memory.experience import Experience, HardwareConfig

# The parameters a memory decision may recommend (05A C17).
RECOMMENDABLE = (
    'open_aperture_m',
    'approach_speed',
    'contact_speed',
    'initial_effort',
    'hold_effort',
)


class _Native(Protocol):
    @property
    def value(self) -> float:
        """Return the value in native units."""

    @property
    def quantity(self) -> str:
        """Return the physical quantity the value is."""

    @property
    def unit(self) -> str:
        """Return the native unit."""


class FrozenParameters(Protocol):
    """The frozen adaptive parameters of one gripper and backend (as configured)."""

    @property
    def approach_speed(self) -> _Native:
        """Return the approach speed."""

    @property
    def approach_until_margin_m(self) -> float | None:
        """Return the approach margin."""

    @property
    def contact_speed(self) -> _Native:
        """Return the closing speed."""

    @property
    def contact_effort(self) -> _Native:
        """Return the initial effort."""

    @property
    def hold_effort(self) -> _Native:
        """Return the holding effort."""

    @property
    def effort_min(self) -> float:
        """Return the lowest effort."""

    @property
    def effort_max(self) -> float:
        """Return the highest effort."""

    def open_aperture(self, category: str | None) -> float:
        """Return the opening for a declared category."""
        ...


class FrozenConfig(Protocol):
    """The frozen adaptive configuration (the application's AdaptiveConfig)."""

    @property
    def version(self) -> str:
        """Return the configuration version."""

    @property
    def status(self) -> str:
        """Return the configuration status."""

    @property
    def sha256(self) -> str:
        """Return the configuration digest."""

    @property
    def sensing_calibration(self) -> str:
        """Return the sensing calibration the configuration was frozen with."""

    def parameters(self, gripper: str, backend: str) -> FrozenParameters:
        """Return the parameters of ``gripper``/``backend``."""
        ...


@dataclass(frozen=True)
class ParameterTuple:
    """One combination of initial grasp parameters, native units."""

    open_aperture_m: float | None
    approach_speed: float | None
    approach_until_margin_m: float | None
    contact_speed: float | None
    initial_effort: float | None
    hold_effort: float | None
    effort_unit: str
    speed_unit: str

    @classmethod
    def of(cls, experience: Experience) -> ParameterTuple:
        """Return the initial parameters a past trial actually ran."""
        initial = experience.initial_parameters
        return cls(
            initial.open_aperture_m,
            initial.approach_speed,
            initial.approach_until_margin_m,
            initial.contact_speed,
            initial.effort,
            initial.hold_effort,
            experience.hardware.effort_unit,
            experience.hardware.speed_unit,
        )

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {f.name: getattr(self, f.name) for f in fields(self)}


@dataclass(frozen=True)
class Baseline:
    """The frozen adaptive configuration's parameters for one trial."""

    gripper: str
    backend: str
    category: str | None
    parameters: ParameterTuple
    effort_min: float
    effort_max: float
    config: dict[str, str]  # the adaptive configuration's identity

    @classmethod
    def of(
        cls, config: FrozenConfig, gripper: str, backend: str, category: str | None
    ) -> Baseline:
        """Return the frozen baseline of ``gripper``/``backend`` for a declared category."""
        parameters = config.parameters(gripper, backend)
        return cls(
            gripper,
            backend,
            category,
            ParameterTuple(
                parameters.open_aperture(category),
                parameters.approach_speed.value,
                parameters.approach_until_margin_m,
                parameters.contact_speed.value,
                parameters.contact_effort.value,
                parameters.hold_effort.value,
                parameters.contact_effort.unit,
                parameters.contact_speed.unit,
            ),
            parameters.effort_min,
            parameters.effort_max,
            {
                'version': config.version,
                'status': config.status,
                'sha256': config.sha256,
            },
        )

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'gripper': self.gripper,
            'backend': self.backend,
            'category': self.category,
            'parameters': self.parameters.to_dict(),
            'effort_range': [self.effort_min, self.effort_max],
            'config': dict(self.config),
        }


def hardware_of(config: FrozenConfig, gripper: str, backend: str) -> HardwareConfig:
    """Return the hardware semantics the frozen configuration runs ``gripper``/``backend`` with."""
    parameters = config.parameters(gripper, backend)
    return HardwareConfig(
        gripper_id=gripper,
        backend_id=backend,
        effort_quantity=parameters.contact_effort.quantity,
        effort_unit=parameters.contact_effort.unit,
        speed_quantity=parameters.contact_speed.quantity,
        speed_unit=parameters.contact_speed.unit,
        sensing_calibration=config.sensing_calibration,
    )

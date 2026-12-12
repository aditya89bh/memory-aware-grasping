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
The experimental signal catalogue: what each prototype signal is, and is not.

Every signal belongs to one class:

- ``STOCK``: the stock gripper (or its standard driver) reports an
  equivalent; ``equivalence`` says whether the simulated signal matches it
  exactly or only in part;
- ``ESTIMATED``: computed from stock signals and the issued command by a
  stated algorithm that can be wrong;
- ``INSTRUMENTED``: needs add-on hardware (an instrumented gripper), with a
  sensor model whose parameters are assumptions unless calibrated;
- ``PRIVILEGED``: simulator ground truth, for the evaluator only.

Vendor facts are from the vendors' public documentation and marked *to
verify* against the exact hardware and driver versions; none is invented.
Every signal is disabled by default.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class SignalClass(Enum):
    """Where a signal comes from."""

    STOCK = 'stock'
    ESTIMATED = 'estimated'
    INSTRUMENTED = 'instrumented'
    PRIVILEGED = 'privileged'


class Availability(Enum):
    """Whether a gripper can provide a signal."""

    NATIVE = 'native'  # the stock gripper or its driver reports it
    ESTIMATED = 'estimated'  # computable from native signals
    ADD_ON = 'add_on'  # needs extra hardware
    NONE = 'none'  # not available on this gripper
    EVALUATOR = 'evaluator'  # simulation ground truth only


class ExperimentalDisabledError(RuntimeError):
    """An experimental signal was used without being enabled."""


@dataclass(frozen=True)
class SignalSpec:
    """One experimental signal."""

    name: str
    signal_class: SignalClass
    unit: dict[str, str]  # gripper -> unit of the simulated signal
    availability: dict[str, Availability]  # gripper -> availability
    hardware_equivalent: dict[str, str]  # gripper -> what the real gripper reports
    equivalence: str  # 'exact', 'partial' or 'none': simulated vs hardware semantics
    provenance: str  # how the simulated value is produced
    limitations: str
    enabled_by_default: bool = False

    def __post_init__(self) -> None:
        """Keep every signal off by default and privileged signals unavailable."""
        if self.enabled_by_default:
            raise ValueError(f'{self.name}: experimental signals are disabled by default')
        if self.signal_class is SignalClass.PRIVILEGED and any(
            a is not Availability.EVALUATOR for a in self.availability.values()
        ):
            raise ValueError(f'{self.name}: a privileged signal is for the evaluator only')
        if set(self.unit) != set(self.availability):
            raise ValueError(f'{self.name}: units and availability must cover the same grippers')


FRANKA, ROBOTIQ = 'franka_hand', 'robotiq_2f85'

CATALOGUE: tuple[SignalSpec, ...] = (
    SignalSpec(
        'joint_position',
        SignalClass.STOCK,
        {FRANKA: 'm', ROBOTIQ: 'rad'},
        {FRANKA: Availability.NATIVE, ROBOTIQ: Availability.NATIVE},
        {
            FRANKA: 'libfranka GripperState.width (m, both fingers; to verify)',
            ROBOTIQ: 'position echo gPO, 0-255 counts over the stroke (to verify)',
        },
        'partial',
        'the simulator joint position on /joint_states (exact, 100 Hz)',
        'no quantisation, noise or driver delay is emulated; the Robotiq reports '
        'counts, not radians',
    ),
    SignalSpec(
        'joint_velocity_estimate',
        SignalClass.ESTIMATED,
        {FRANKA: 'm/s', ROBOTIQ: 'rad/s'},
        {FRANKA: Availability.ESTIMATED, ROBOTIQ: Availability.ESTIMATED},
        {FRANKA: 'none reported (to verify)', ROBOTIQ: 'none reported (to verify)'},
        'none',
        'grasping_control.experimental.velocity from stamped positions',
        'differentiation amplifies quantisation and noise; filtering adds delay',
    ),
    SignalSpec(
        'object_detection_status',
        SignalClass.ESTIMATED,
        {FRANKA: 'enum', ROBOTIQ: 'enum'},
        {FRANKA: Availability.ESTIMATED, ROBOTIQ: Availability.ESTIMATED},
        {
            FRANKA: 'no continuous detection: the grasp action result and '
            'GripperState.is_grasped judge the width against the grasp command '
            "epsilon window (to verify); it needs the object's expected width",
            ROBOTIQ: 'gOBJ: moving, stopped by contact while opening or closing, '
            'or at the requested position (to verify); the firmware infers it from '
            'the fingers stopping, not from a contact sensor',
        },
        'partial',
        'grasping_control.experimental.detection from stamped positions and the command',
        'a stall is not an object: a jam or a mechanical stop look the same; a '
        'dropped object is seen only if the fingers then move',
    ),
    SignalSpec(
        'actuator_effort',
        SignalClass.STOCK,
        {FRANKA: 'N', ROBOTIQ: 'N*m'},
        {FRANKA: Availability.NONE, ROBOTIQ: Availability.NATIVE},
        {
            FRANKA: 'none: no force or current in GripperState (to verify)',
            ROBOTIQ: 'motor current gCU (to verify scale), which includes friction and '
            'gear losses',
        },
        'partial',
        'grasping_simulation.instrumented.actuator_effort: the simulated actuator '
        'output (Robotiq driver torque)',
        'kept as a torque: no motor/transmission model maps it to a current; the '
        'Franka value has no hardware counterpart and is not offered',
    ),
    SignalSpec(
        'fingertip_touch',
        SignalClass.INSTRUMENTED,
        {FRANKA: 'N', ROBOTIQ: 'N'},
        {FRANKA: Availability.ADD_ON, ROBOTIQ: Availability.ADD_ON},
        {
            FRANKA: 'none stock; an add-on tactile pad or FSR per finger',
            ROBOTIQ: 'none stock; an add-on tactile pad or FSR per finger',
        },
        'none',
        'grasping_simulation.instrumented touch sensors (MuJoCo touch, per finger)',
        'no calibrated pad model: close to ground truth; noise, resolution and '
        'threshold are assumptions; normal force only, no shear or slip direction',
    ),
    SignalSpec(
        'object_state_and_contacts',
        SignalClass.PRIVILEGED,
        {FRANKA: 'm, N', ROBOTIQ: 'm, N'},
        {FRANKA: Availability.EVALUATOR, ROBOTIQ: Availability.EVALUATOR},
        {FRANKA: 'none on the gripper', ROBOTIQ: 'none on the gripper'},
        'none',
        'mjData object pose, contacts and joint velocities',
        'exact; evaluator only, never an application input',
    ),
)


def spec(name: str) -> SignalSpec:
    """Return the catalogue entry ``name``."""
    for entry in CATALOGUE:
        if entry.name == name:
            return entry
    raise KeyError(name)


def require_enabled(name: str, enabled: frozenset[str] = frozenset()) -> SignalSpec:
    """Return ``name``'s entry if it is in ``enabled``; raise otherwise."""
    entry = spec(name)
    if name not in enabled:
        raise ExperimentalDisabledError(f'{name} is experimental and disabled')
    if entry.signal_class is SignalClass.PRIVILEGED:
        raise ExperimentalDisabledError(f'{name} is privileged: evaluator only')
    return entry

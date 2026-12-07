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
Gripper parameter response experiments (headless, deterministic).

A *trial* commands one force-actuated gripper (actuation force_pid) from
open to a target position with a speed and an effort limit, with or without
a grasp object, and measures the response in the MuJoCo Python bindings.
The position loop is the headless replica of the ROS 2 loop
(grasping_simulation.force_control): the reference ramps at the speed, and
the PID output is clamped to the effort, as the gripper command gateway
configures it.

Measurements use simulator ground truth (contacts, object pose, actuator
force). They evaluate the simulated gripper and are never inputs to a
controller. MuJoCo is deterministic for the same model and inputs, so a
trial gives the same numbers every time on the same build.

This module is internal benchmark tooling and can be replaced; it is not an
application interface. The experiment grid is configured in
benchmarks/gripper_parameter_response/config.yaml.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import asdict, dataclass
import itertools
import math
from pathlib import Path
from typing import Any

from grasping_simulation import scenes
from grasping_simulation.contacts import object_contact_forces
from grasping_simulation.force_control import load_gains, RampController
import numpy as np
import yaml


@dataclass(frozen=True)
class GripperGrid:
    """The parameter grid and constants of one gripper (native units)."""

    opened: float
    targets: tuple[float, ...]
    speeds: tuple[float, ...]
    efforts: tuple[float, ...]
    objects: tuple[str | None, ...]
    tolerance: float  # reached if within this of the target
    hold: float  # s simulated after the ramp ends


@dataclass(frozen=True)
class Trial:
    """One commanded motion."""

    gripper: str
    object_name: str | None
    target: float
    speed: float
    effort: float


@dataclass(frozen=True)
class Measurement:
    """The measured response to a trial (None: did not occur)."""

    final_position: float
    reached: bool  # within the tolerance of the target at the end
    motion_time: float  # s from the ramp start to 90 % of the final travel
    tracking_error: float  # largest |reference - position| before contact
    first_contact_time: float | None  # s from the ramp start
    actuator_force: float  # |actuator force| at the end, effort unit
    contact_force: float  # N, total normal force of the gripper on the object
    object_displacement: float  # m, of the object from its start to the end


def load_grid(config_file: Path) -> dict[str, GripperGrid]:
    """Read the experiment grid of each gripper from ``config_file``."""
    with config_file.open(encoding='utf-8') as stream:
        data: dict[str, Any] = yaml.safe_load(stream)
    grids = {}
    for gripper, entry in data['grippers'].items():
        if gripper not in scenes.GRIPPERS:
            raise ValueError(f'unknown gripper {gripper!r}')
        objects = tuple(None if name in (None, 'none') else str(name) for name in entry['objects'])
        for name in objects:
            if name is not None and name not in scenes.OBJECTS:
                raise ValueError(f'{gripper}: unknown object {name!r}')
        grids[gripper] = GripperGrid(
            opened=float(entry['opened']),
            targets=tuple(float(value) for value in entry['targets']),
            speeds=tuple(float(value) for value in entry['speeds']),
            efforts=tuple(float(value) for value in entry['efforts']),
            objects=objects,
            tolerance=float(entry['tolerance']),
            hold=float(entry['hold']),
        )
    return grids


def trials(gripper: str, grid: GripperGrid) -> Iterator[Trial]:
    """Yield every trial of the grid, in a fixed order."""
    for object_name, target, speed, effort in itertools.product(
        grid.objects, grid.targets, grid.speeds, grid.efforts
    ):
        yield Trial(gripper, object_name, target, speed, effort)


def run_trial(
    trial: Trial, grid: GripperGrid, directory: Path, mjcf_dir: Path, config_dir: Path
) -> Measurement:
    """Run ``trial`` from the open position; return its measurement."""
    joint = scenes.GRIPPERS[trial.gripper].actuator
    root = scenes.GRIPPERS[trial.gripper].root_body
    gains = load_gains(config_dir / trial.gripper / 'pids.yaml', joint)
    with scenes.headless_scene(
        trial.gripper, trial.object_name, directory, mjcf_dir, 'force_pid'
    ) as sim:
        controller = RampController(sim, joint, gains)
        controller.effort = trial.effort
        fastest = max(grid.speeds)
        travel_to_open = abs(grid.opened - controller.position())
        controller.move(grid.opened, fastest, travel_to_open / fastest + 0.5)
        has_object = trial.object_name is not None
        start = sim.data.body('object').xpos.copy() if has_object else None
        begin = sim.time
        duration = abs(trial.target - grid.opened) / trial.speed + grid.hold
        samples = []
        first_contact: float | None = None
        tracking = 0.0
        for time, reference, position in controller.ramp(trial.target, trial.speed, duration):
            samples.append((time - begin, position))
            if (
                has_object
                and first_contact is None
                and object_contact_forces(sim.model, sim.data, 'object', root)
            ):
                first_contact = time - begin
            if first_contact is None:
                tracking = max(tracking, abs(reference - position))
        final = controller.position()
        contact = 0.0
        displacement = 0.0
        if start is not None:
            forces = object_contact_forces(sim.model, sim.data, 'object', root)
            contact = sum(forces.values())
            displacement = float(np.linalg.norm(sim.data.body('object').xpos - start))
        return Measurement(
            final_position=final,
            reached=abs(final - trial.target) <= grid.tolerance,
            motion_time=_time_to_fraction(samples, grid.opened, final, 0.9),
            tracking_error=tracking,
            first_contact_time=first_contact,
            actuator_force=abs(float(sim.data.actuator(joint).force[0])),
            contact_force=contact,
            object_displacement=displacement,
        )


def _time_to_fraction(
    samples: list[tuple[float, float]], start: float, end: float, fraction: float
) -> float:
    """Return the first time the position covers ``fraction`` of start -> end."""
    if math.isclose(start, end, abs_tol=1e-9):
        return 0.0
    level = start + fraction * (end - start)
    direction = 1.0 if end > start else -1.0
    return next(t for t, position in samples if (position - level) * direction >= 0)


def run_grid(
    gripper: str, grid: GripperGrid, directory: Path, mjcf_dir: Path, config_dir: Path
) -> list[dict[str, object]]:
    """Run every trial of ``gripper``'s grid; return one record per trial."""
    return [
        {**asdict(trial), **asdict(run_trial(trial, grid, directory, mjcf_dir, config_dir))}
        for trial in trials(gripper, grid)
    ]

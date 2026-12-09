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
Tuning trials of the conventional grasp baseline (evaluator side, headless).

A *tuning trial* runs one conventional grasp of a force-actuated gripper
(actuation force_pid) with fixed native parameters: open to the profile's
opening, close towards the profile's closing target at the speed with the
PID output clamped to the effort, keep that target commanded for the
observation window, and then test retention independently: the support
(pedestal) is removed and a downward load is applied to the object for the
evaluator's window (``evaluation.RetentionCriteria``). The object's
displacement under the load gives the evaluator's retention label.

Every measurement here is simulator ground truth (contacts, object pose,
actuator force). It is used offline, to choose the baseline's fixed
parameters on the development objects and to report them on the held-out
objects; it is never an input to a controller and never enters an
application record. The position loop is the headless replica of the
gateway's trajectory backend (``force_control.RampController``), as in
``parameter_response``.

Parameters stay in each gripper's native units (Franka: m, m/s, N of
tendon force; Robotiq: rad, rad/s, N*m of driver torque). Summaries and
selection work on one gripper at a time; a Franka effort is never compared
with a Robotiq effort.

Selection rule (fixed before any run, ``select``): among the grid's
combinations, keep those with the highest retention rate on the
development trials; prefer those whose next lower effort in the grid also
has that rate (a one-step margin); then the lowest effort; then the
shortest mean closing duration; then the lowest speed.

Internal benchmark tooling; can be replaced. Configured in
benchmarks/conventional_baseline_tuning/config.yaml.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass
import math
from pathlib import Path
from statistics import fmean

from grasping_simulation import scenes
from grasping_simulation.contacts import object_contact_forces
from grasping_simulation.evaluation import EvaluatorLabel, label_retention, RetentionCriteria
from grasping_simulation.force_control import load_gains, RampController
import numpy as np

SUPPORT_GEOM = 'pedestal'
OBJECT_BODY = 'object'
OBJECT_JOINT = 'object_joint'


@dataclass(frozen=True)
class TuningTrial:
    """One conventional grasp with fixed native parameters."""

    gripper: str
    object_name: str
    split: str  # 'development' or 'held_out'
    repetition: int
    opened: float  # native open position (profile's open aperture)
    target: float  # native closing target (profile's close target aperture)
    speed: float  # native speed
    effort: float  # native effort
    offset_m: tuple[float, float] = (0.0, 0.0)  # object placement offset, x and y

    def __post_init__(self) -> None:
        """Require finite values and a positive speed and effort."""
        values = (self.opened, self.target, self.speed, self.effort, *self.offset_m)
        if not all(math.isfinite(value) for value in values):
            raise ValueError('trial values must be finite')
        if self.speed <= 0.0 or self.effort <= 0.0:
            raise ValueError('speed and effort must be positive')


@dataclass(frozen=True)
class TrialSettings:
    """Constants of a gripper's tuning trials (native units)."""

    observation_window_s: float  # target kept commanded before the retention test
    settle_tolerance: float  # position band that counts as settled
    open_speed: float  # speed of the move to the open position


@dataclass(frozen=True)
class TuningMeasurement:
    """Evaluator measurements of one tuning trial (None: did not occur)."""

    closing_duration_s: float  # ramp start to the last exit from the settled band
    first_contact_s: float | None  # ramp start to first gripper-object contact
    final_position: float  # native, before the load
    actuator_effort: float  # |actuator force| before the load, native effort unit
    effort_saturated: bool  # the actuator output is at the effort limit
    contact_force_n: float  # total normal force on the object before the load, N
    displacement_before_load_m: float  # object movement during the grasp
    displacement_under_load_m: float  # object movement during the retention test
    label: EvaluatorLabel


def run_trial(
    trial: TuningTrial,
    settings: TrialSettings,
    criteria: RetentionCriteria,
    directory: Path,
    mjcf_dir: Path,
    config_dir: Path,
    force_n: tuple[float, float, float] | None = None,
) -> TuningMeasurement:
    """
    Run ``trial`` headless and measure it (simulator ground truth).

    The retention load is ``criteria.load_n`` downward, or the world-frame
    force ``force_n`` if given (experimental scenarios' other loads).
    """
    import mujoco

    joint = scenes.GRIPPERS[trial.gripper].actuator
    root = scenes.GRIPPERS[trial.gripper].root_body
    gains = load_gains(config_dir / trial.gripper / 'pids.yaml', joint)
    with scenes.headless_scene(
        trial.gripper, trial.object_name, directory, mjcf_dir, 'force_pid'
    ) as sim:
        placement = sim.data.joint(OBJECT_JOINT).qpos
        placement[0] += trial.offset_m[0]
        placement[1] += trial.offset_m[1]
        mujoco.mj_forward(sim.model, sim.data)
        controller = RampController(sim, joint, gains)
        controller.effort = trial.effort
        travel_to_open = abs(trial.opened - controller.position())
        controller.move(trial.opened, settings.open_speed, travel_to_open / settings.open_speed)
        start = sim.data.body(OBJECT_BODY).xpos.copy()
        begin = sim.time
        duration = abs(trial.target - trial.opened) / trial.speed + settings.observation_window_s
        samples: list[tuple[float, float]] = []
        first_contact: float | None = None
        for time, _, position in controller.ramp(trial.target, trial.speed, duration):
            samples.append((time - begin, position))
            if first_contact is None and object_contact_forces(
                sim.model, sim.data, OBJECT_BODY, root
            ):
                first_contact = time - begin
        final = controller.position()
        effort = abs(float(sim.data.actuator(joint).force[0]))
        contact = sum(object_contact_forces(sim.model, sim.data, OBJECT_BODY, root).values())
        before_load = sim.data.body(OBJECT_BODY).xpos.copy()
        # Retention test: remove the support, apply the load, keep the target commanded.
        support = sim.model.geom(SUPPORT_GEOM).id
        sim.model.geom_contype[support] = 0
        sim.model.geom_conaffinity[support] = 0
        load = (0.0, 0.0, -criteria.load_n) if force_n is None else force_n
        sim.data.xfrc_applied[sim.model.body(OBJECT_BODY).id, :3] = load
        for _ in controller.ramp(trial.target, trial.speed, criteria.window_s):
            pass
        under_load = float(np.linalg.norm(sim.data.body(OBJECT_BODY).xpos - before_load))
        return TuningMeasurement(
            closing_duration_s=settled_time(samples, final, settings.settle_tolerance),
            first_contact_s=first_contact,
            final_position=final,
            actuator_effort=effort,
            effort_saturated=effort >= 0.99 * trial.effort,
            contact_force_n=contact,
            displacement_before_load_m=float(np.linalg.norm(before_load - start)),
            displacement_under_load_m=under_load,
            label=label_retention(under_load, criteria),
        )


def settled_time(samples: Sequence[tuple[float, float]], final: float, tolerance: float) -> float:
    """Return the time after which every sample stays within ``tolerance`` of ``final``."""
    settled = 0.0
    for time, position in samples:
        if abs(position - final) > tolerance:
            settled = time
    return settled


def placement_offsets(seed: int, count: int, max_offset_m: float) -> list[tuple[float, float]]:
    """Return ``count`` reproducible object placement offsets (the first is zero)."""
    if count < 1 or not max_offset_m >= 0.0:
        raise ValueError('need at least one repetition and a non-negative offset')
    rng = np.random.default_rng(seed)
    offsets = [(0.0, 0.0)]
    for _ in range(count - 1):
        x, y = rng.uniform(-max_offset_m, max_offset_m, size=2)
        offsets.append((float(x), float(y)))
    return offsets


def trial_record(trial: TuningTrial, measurement: TuningMeasurement) -> dict[str, object]:
    """Return one JSON-ready record of a trial and its measurement."""
    record: dict[str, object] = {**asdict(trial), **asdict(measurement)}
    record['offset_m'] = list(trial.offset_m)
    record['label'] = measurement.label.value
    return record


@dataclass(frozen=True)
class Summary:
    """The development trials of one gripper's speed and effort combination."""

    gripper: str
    speed: float
    effort: float
    trials: int
    retained: int
    retention_rate: float
    mean_closing_duration_s: float
    max_closing_duration_s: float
    mean_actuator_effort: float  # native effort unit of this gripper
    mean_contact_force_n: float
    max_displacement_under_load_m: float
    repeatable: bool  # every object's repetitions have the same label


def _number(record: Mapping[str, object], key: str) -> float:
    value = record[key]
    if not isinstance(value, int | float):
        raise ValueError(f'{key} must be a number, got {value!r}')
    return float(value)


def summarize(records: Iterable[Mapping[str, object]]) -> list[Summary]:
    """Summarize trial records by speed and effort (one gripper only)."""
    groups: dict[tuple[float, float], list[Mapping[str, object]]] = {}
    grippers: set[object] = set()
    for record in records:
        grippers.add(record['gripper'])
        key = (_number(record, 'speed'), _number(record, 'effort'))
        groups.setdefault(key, []).append(record)
    if len(grippers) > 1:
        raise ValueError(f'summaries are per gripper, got {sorted(map(str, grippers))}')
    summaries = []
    for (speed, effort), group in sorted(groups.items()):
        retained = sum(1 for r in group if r['label'] == EvaluatorLabel.RETAINED.value)
        labels: dict[object, set[object]] = {}
        for r in group:
            labels.setdefault(r['object_name'], set()).add(r['label'])
        durations = [_number(r, 'closing_duration_s') for r in group]
        summaries.append(
            Summary(
                gripper=str(next(iter(grippers))),
                speed=speed,
                effort=effort,
                trials=len(group),
                retained=retained,
                retention_rate=retained / len(group),
                mean_closing_duration_s=fmean(durations),
                max_closing_duration_s=max(durations),
                mean_actuator_effort=fmean(_number(r, 'actuator_effort') for r in group),
                mean_contact_force_n=fmean(_number(r, 'contact_force_n') for r in group),
                max_displacement_under_load_m=max(
                    _number(r, 'displacement_under_load_m') for r in group
                ),
                repeatable=all(len(found) == 1 for found in labels.values()),
            )
        )
    return summaries


def select(summaries: Sequence[Summary]) -> Summary:
    """Return the combination chosen by the fixed selection rule (module docstring)."""
    if not summaries:
        raise ValueError('nothing to select from')
    if len({s.gripper for s in summaries}) > 1:
        raise ValueError('selection is per gripper')
    best = max(s.retention_rate for s in summaries)
    efforts = sorted({s.effort for s in summaries})

    def margin(summary: Summary) -> bool:
        lower = [e for e in efforts if e < summary.effort]
        if not lower:
            return False
        below = [s for s in summaries if s.speed == summary.speed and s.effort == lower[-1]]
        return bool(below) and below[0].retention_rate >= best

    candidates = [s for s in summaries if s.retention_rate >= best]
    return min(
        candidates,
        key=lambda s: (not margin(s), s.effort, s.mean_closing_duration_s, s.speed),
    )

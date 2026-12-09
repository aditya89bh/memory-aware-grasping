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
Record development trials headless, with application and evaluator signals apart.

Each trial is run like benchmarks/ros_retention/headless.py ``run_trial_v2``
(frozen conventional profile, anchored support, 0.5 s settle, open, grasp
with the observation window, support removal, load, post-load) on the
instrumented gripper (grasping_simulation.instrumented), and sampled once
per control period (100 Hz, the rate of /joint_states). Per sample:

- application-visible: the stamp, the actuated joint position (and the
  Franka's second finger), and the issued command;
- experimental sensing (not application inputs): the simulated actuator
  output and the fingertip touch readings;
- evaluator ground truth: the joint's true velocity, the gripper-object
  contact force and the object's position.

Besides the scenarios, three empty-gripper trials per gripper and profile
category: closing to the profile's grasp target with no object
(``empty``), closing to the fully closed position (``closed_stop``) and
opening from there to fully open (``open_stop``).

Criterion v2 classifies every scenario trial with the evaluator's
measurements, as run_scenario_v2 does; the classification must equal the
committed headless_v2.jsonl (the sensors do not change the physics). The
development split only: never the reserved evaluation split.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
import sys
import tempfile
from typing import Any

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'ros_retention'))
from grasping_control.application.grippers import create_adapter  # noqa: E402
from grasping_control.application.profiles import load_profiles  # noqa: E402
from grasping_control.application.records import Operation  # noqa: E402
from grasping_control.application.resolution import CapabilityResolver  # noqa: E402
from grasping_control.application.selection import select_profile, TaskContext  # noqa: E402
from grasping_control.capabilities import load_capabilities  # noqa: E402
from grasping_simulation import evaluation as ev  # noqa: E402
from grasping_simulation import instrumented, scenes  # noqa: E402
from grasping_simulation.contacts import object_contact_forces  # noqa: E402
from grasping_simulation.experimental_scenarios import Scenario, ScenarioSet  # noqa: E402
from grasping_simulation.headless import HeadlessSimulation  # noqa: E402
import headless  # noqa: E402  (benchmarks/ros_retention/headless.py)
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

CATEGORIES = ('small', 'medium', 'large')
# The fully closed and fully open positions (MJCF joint ranges).
CLOSED = {'franka_hand': 0.0, 'robotiq_2f85': 0.8}
OPENED = {'franka_hand': 0.04, 'robotiq_2f85': 0.0}
CLOSING_SIGN = {'franka_hand': -1.0, 'robotiq_2f85': 1.0}


@dataclass
class Series:
    """The samples of one trial, column by column."""

    trial_id: str
    gripper: str
    kind: str  # 'scenario', 'empty', 'closed_stop' or 'open_stop'
    object_name: str | None
    load: str | None
    closing_sign: float
    command: dict[str, float] = field(default_factory=dict)  # the measured motion's command
    phases: dict[str, tuple[float, float]] = field(default_factory=dict)
    columns: dict[str, list[float]] = field(default_factory=dict)
    classification: str | None = None  # criterion v2 (scenario trials only)
    reason: str | None = None

    def add(self, **values: float) -> None:
        """Append one sample."""
        for name, value in values.items():
            self.columns.setdefault(name, []).append(float(value))

    def array(self, name: str) -> np.ndarray:  # type: ignore[type-arg]
        """Return a column as an array."""
        return np.asarray(self.columns[name])

    def to_json(self) -> dict[str, Any]:
        """Return a JSON-serialisable form."""
        return {
            'trial_id': self.trial_id,
            'gripper': self.gripper,
            'kind': self.kind,
            'object_name': self.object_name,
            'load': self.load,
            'closing_sign': self.closing_sign,
            'command': self.command,
            'phases': {k: list(v) for k, v in self.phases.items()},
            'columns': self.columns,
            'classification': self.classification,
            'reason': self.reason,
        }

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> Series:
        """Rebuild from ``to_json``."""
        series = cls(
            data['trial_id'],
            data['gripper'],
            data['kind'],
            data['object_name'],
            data['load'],
            data['closing_sign'],
            data['command'],
            {k: (v[0], v[1]) for k, v in data['phases'].items()},
            data['columns'],
            data['classification'],
            data['reason'],
        )
        return series


class Recorder:
    """Samples a running headless trial."""

    def __init__(
        self, sim: HeadlessSimulation, gripper: str, series: Series, has_object: bool
    ) -> None:
        """Record ``sim`` into ``series``."""
        self.sim = sim
        self.gripper = gripper
        self.series = series
        self.has_object = has_object
        self.actuator = scenes.GRIPPERS[gripper].actuator
        self.root = scenes.GRIPPERS[gripper].root_body

    def sample(self, reference: float) -> None:
        """Append the current state."""
        sim, data = self.sim, self.sim.data
        joints = scenes.GRIPPERS[self.gripper].interface_joints
        touch = instrumented.touch(sim.model, data, self.gripper)
        left, right = (touch[body] for body in instrumented.TOUCH_SITES[self.gripper])
        values = {
            't': sim.time,
            'reference': reference,
            'position': float(data.joint(self.actuator).qpos[0]),
            'position2': float(data.joint(joints[-1]).qpos[0]),
            'true_velocity': float(data.joint(self.actuator).qvel[0]),
            'actuator_effort': instrumented.actuator_effort(data, self.actuator),
            'touch_left': left,
            'touch_right': right,
        }
        if self.has_object:
            forces = object_contact_forces(sim.model, data, 'object', self.root)
            position = data.body('object').xpos
            values.update(
                contact_force=sum(forces.values()),
                contact_bodies=float(len(forces)),
                object_x=float(position[0]),
                object_y=float(position[1]),
                object_z=float(position[2]),
            )
        self.series.add(**values)

    def run(self, phase: str, samples: Iterator[tuple[float, float, float]]) -> None:
        """Record every control period of ``samples`` (RampController.ramp) as ``phase``."""
        start = self.sim.time
        for _, reference, _ in samples:
            self.sample(reference)
        self.series.phases[phase] = (start, self.sim.time)


def record_scenario(scenarios: ScenarioSet, scenario: Scenario, directory: Path) -> Series:
    """Run ``scenario`` as run_trial_v2 does, recording it; classify with criterion v2."""
    from ament_index_python.packages import get_package_share_directory
    from grasping_simulation.force_control import load_gains, RampController

    trial, _ = headless.headless_trial(scenario)
    settings = headless.SETTINGS[scenario.gripper]
    share = Path(get_package_share_directory('grasping_simulation'))
    joint = scenes.GRIPPERS[trial.gripper].actuator
    gains = load_gains(share / 'config' / trial.gripper / 'pids.yaml', joint)
    window = float(scenarios.retention['window_s'])
    post_load = float(scenarios.retention['post_load_s'])
    series = Series(
        headless.trial_id(scenario),
        scenario.gripper,
        'scenario',
        scenario.object_name,
        scenario.load.name,
        CLOSING_SIGN[scenario.gripper],
    )
    with scenes.headless_scene(
        trial.gripper,
        trial.object_name,
        directory,
        share / 'mjcf',
        'force_pid',
        removable_support=True,
        support=scenarios.support,
        instrumented=True,
    ) as sim:
        placed = sim.data.joint('object_joint').qpos
        placed[0] += trial.offset_m[0]
        placed[1] += trial.offset_m[1]
        mujoco.mj_forward(sim.model, sim.data)
        target = sim.data.body('object').xpos.copy()
        body = sim.data.body('object')
        controller = RampController(sim, joint, gains)
        controller.effort = trial.effort
        recorder = Recorder(sim, trial.gripper, series, True)
        first = None
        rest_motion = 0.0
        while sim.time < headless.SETTLE_S:
            controller.update()
            sim.step(controller._steps)
            recorder.sample(controller.reference)
            if sim.time >= headless.RESET_SKIP_S:
                if first is None:
                    first = body.xpos.copy()
                rest_motion = max(rest_motion, float(np.linalg.norm(body.xpos - first)))
        series.phases['settle'] = (0.0, sim.time)
        rest = body.xpos.copy()
        tilt = headless._tilt_deg(body.xquat)
        travel = abs(trial.opened - controller.position())
        ranges = scenes.joint_ranges(trial.gripper)

        def excursion() -> float:
            return max(
                ev.joint_excursion(float(sim.data.joint(name).qpos[0]), *limits)
                for name, limits in ranges.items()
            )

        path = [(sim.time, tuple(body.xpos))]
        excursions = [excursion()]

        def tracked(
            samples: Iterator[tuple[float, float, float]],
        ) -> Iterator[tuple[float, float, float]]:
            for sample in samples:
                path.append((sample[0], tuple(body.xpos)))
                excursions.append(excursion())
                yield sample

        recorder.run(
            'open',
            tracked(
                controller.ramp(trial.opened, settings.open_speed, travel / settings.open_speed)
            ),
        )
        series.command = {
            't0': sim.time,
            'start': controller.position(),
            'target': trial.target,
            'speed': trial.speed,
            'effort': trial.effort,
        }
        closing = abs(trial.target - trial.opened) / trial.speed
        recorder.run('close', tracked(controller.ramp(trial.target, trial.speed, closing)))
        recorder.run(
            'window',
            tracked(controller.ramp(trial.target, trial.speed, settings.observation_window_s)),
        )
        held = body.xpos.copy()
        support = sim.data.joint(scenes.SUPPORT_JOINT)
        support.qpos[0] = headless.SUPPORT_PARKING_X
        support.qvel[:] = 0.0
        mujoco.mj_forward(sim.model, sim.data)
        start = body.xpos.copy()
        sim.data.xfrc_applied[sim.model.body('object').id, :3] = scenario.load.force_n
        recorder.run('load', controller.ramp(trial.target, trial.speed, window))
        loaded = body.xpos.copy()
        recorder.run('margin', controller.ramp(trial.target, trial.speed, headless.LOAD_MARGIN_S))
        sim.data.xfrc_applied[sim.model.body('object').id, :3] = 0.0
        recorder.run('post', controller.ramp(trial.target, trial.speed, post_load))
        after = body.xpos.copy()
    phases = {
        ev.PLACEMENT_ERROR: float(np.linalg.norm(rest - target)),
        ev.PLACEMENT_TILT: tilt,
        ev.REST_MOTION: rest_motion,
        ev.GRASP_DISPLACEMENT: float(np.linalg.norm(held - rest)),
        ev.REMOVAL_DISPLACEMENT: float(np.linalg.norm(start - held)),
        ev.LOAD_DISPLACEMENT: float(np.linalg.norm(loaded - start)),
        ev.POST_LOAD_DISPLACEMENT: float(np.linalg.norm(after - start)),
        ev.LOAD_APPLIED: 1.0,
        ev.LOAD_WINDOW: window,
        ev.GRASP_PEAK_SPEED: ev.peak_speed(path),
        ev.GRASP_JOINT_EXCURSION: max(excursions),
    }
    criteria = ev.RetentionCriteriaV2(
        **dict(scenarios.retention), load_n=float(np.linalg.norm(scenario.load.force_n))
    )
    result = ev.classify_retention_v2(phases, criteria)
    series.classification = result.classification.value
    series.reason = result.reason
    return series


def category_command(gripper: str, category: str) -> tuple[float, float, float, float]:
    """Return the frozen profile's (opened, target, speed, effort) for ``category``."""
    catalog = load_capabilities()
    profiles = load_profiles(catalog)
    context = TaskContext('headless', object_category=category)
    profile = select_profile(profiles, gripper, headless.BACKEND, context).profile
    resolver = CapabilityResolver(
        create_adapter(catalog, gripper, headless.BACKEND, headless.CONTROL_CONFIG)
    )
    opening = resolver.resolve(profile.command(Operation.OPEN, 'empty-open')).native
    grasp = resolver.resolve(profile.command(Operation.GRASP, 'empty-grasp')).native
    assert grasp.speed is not None and grasp.effort is not None
    return opening.position, grasp.position, grasp.speed, grasp.effort


def record_empty(gripper: str, category: str, kind: str, directory: Path) -> Series:
    """Run an empty-gripper trial: 'empty', 'closed_stop' or 'open_stop'."""
    from ament_index_python.packages import get_package_share_directory
    from grasping_simulation.force_control import load_gains, RampController

    opened, target, speed, effort = category_command(gripper, category)
    share = Path(get_package_share_directory('grasping_simulation'))
    joint = scenes.GRIPPERS[gripper].actuator
    gains = load_gains(share / 'config' / gripper / 'pids.yaml', joint)
    series = Series(
        f'{kind}-{gripper}-{category}', gripper, kind, None, None, CLOSING_SIGN[gripper]
    )
    window = headless.SETTINGS[gripper].observation_window_s
    with scenes.headless_scene(
        gripper, None, directory, share / 'mjcf', 'force_pid', instrumented=True
    ) as sim:
        controller = RampController(sim, joint, gains)
        controller.effort = effort
        recorder = Recorder(sim, gripper, series, False)
        open_speed = headless.SETTINGS[gripper].open_speed
        travel = abs(opened - controller.position())
        recorder.run('open', controller.ramp(opened, open_speed, travel / open_speed))
        goal = CLOSED[gripper] if kind in ('closed_stop', 'open_stop') else target
        if kind == 'open_stop':
            recorder.run(
                'close', controller.ramp(goal, speed, abs(goal - opened) / speed + window)
            )
            goal, speed = OPENED[gripper], open_speed
        series.command = {
            't0': sim.time,
            'start': controller.position(),
            'target': goal,
            'speed': speed,
            'effort': effort,
        }
        duration = abs(goal - controller.position()) / speed
        phase = 'reopen' if kind == 'open_stop' else 'close'
        recorder.run(phase, controller.ramp(goal, speed, duration))
        recorder.run('window', controller.ramp(goal, speed, window))
    return series


def development_scenarios(scenarios: ScenarioSet) -> list[Scenario]:
    """Return the development split's scenarios (never the reserved split)."""
    return scenarios.scenarios('development')


def record_all(scenarios: ScenarioSet, grippers: tuple[str, ...]) -> list[Series]:
    """Record every development scenario and the empty-gripper trials of ``grippers``."""
    records = []
    with tempfile.TemporaryDirectory() as scratch:
        for gripper in grippers:
            for category in CATEGORIES:
                for kind in ('empty', 'closed_stop', 'open_stop'):
                    records.append(record_empty(gripper, category, kind, Path(scratch)))
        for scenario in development_scenarios(scenarios):
            if scenario.gripper in grippers:
                records.append(record_scenario(scenarios, scenario, Path(scratch)))
    return records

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

r"""
Closing-axis observability feasibility (05D C03-C05): bounded headless checks.

**Development only; design checks, not acceptance.** Every number this
harness writes is a property of the simulated mechanism and of ideal rays
(no sensor noise): the upper bound of what a candidate could observe.
Nothing here is evidence for a validation, and no threshold is fitted to
the 05C results.

Two kinds of check, declared in ``CASES`` before any was run:

``geometry``
    Kinematic (no dynamics). The object is grasped once (headless, the
    frozen controller's hold effort as the actuator's force limit), then
    the *object alone* is moved by declared translations and rotations
    while the fingers stay where they are. Every candidate probe is read
    for each pose: the change of its reading is its sensitivity to that
    motion. Probes that a finger blocks, or that read nothing, are marked.

``functional``
    Dynamic. The object is grasped, the support's collisions are removed
    (as the evaluator removes the support), and a declared external load
    acts on the object for 1 s, as the 05C perturbations did (force at the
    centre of mass, world frame). Each sample records the finger joints the
    application observes, every probe, and, **for offline analysis only**,
    the object pose and the pad positions from the simulator (the
    evaluator's view; no probe or monitor reads them).

Probes are rays from world-fixed points (``mujoco.mj_ray`` excluding the
world body, as a world-mounted ``rangefinder`` would): the existing bench
beams, the finger-back lasers, a laser on the exposed lower part of the
gripped faces, an oblique laser and a light curtain of break-beams along
the closing axis below the fingertips.

Headless approximation of the ROS 2 controller (declared, not hidden): the
servo actuator closes towards its closed limit with its force limit set to
the frozen adaptive controller's hold effort (Franka 30 N tendon force,
Robotiq 3.5 N m driver torque). The ROS 2 trajectory backend reaches the
same limit through mujoco_ros2_control; transients differ.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python benchmarks/closing_axis/feasibility.py --output results/closing_axis/feasibility
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import sys
import tempfile
from typing import Any

from grasping_simulation import experimental_scenarios, retention_sensors, scenes
import mujoco
import numpy as np
from numpy.typing import NDArray

SCHEMA = 'closing-axis-feasibility/1'
OUTPUT = Path('results/closing_axis/feasibility')
CLOSING = {'franka_hand': 1, 'robotiq_2f85': 0}
FREE = {'franka_hand': 0, 'robotiq_2f85': 1}
# The frozen adaptive controller 1.0.0's hold effort (adaptive_controllers.yaml).
HOLD_EFFORT = {'franka_hand': 30.0, 'robotiq_2f85': 3.5}
# Closed targets of the actuated tendon (m for Franka, rad for Robotiq) and
# the stiffness of the saturated loop (N/m, N m/rad): saturated whenever the
# fingers are more than a few tenths of a millimetre or milliradian open.
CLOSED_CTRL = {'franka_hand': 0.0, 'robotiq_2f85': 0.8}
HOLD_GAIN = {'franka_hand': 1.0e5, 'robotiq_2f85': 1.0e4}
FINGER_BODIES = {
    'franka_hand': ('left_finger', 'right_finger'),
    'robotiq_2f85': ('left_pad', 'right_pad'),
}
# Joints the application observes (the adapters' readings).
OBSERVED_JOINTS = {
    'franka_hand': ('finger_joint1', 'finger_joint2'),
    'robotiq_2f85': ('left_driver_joint',),
}
# Diagnostic only (the Robotiq application cannot observe them).
MECHANISM_JOINTS = {
    'franka_hand': ('finger_joint1', 'finger_joint2'),
    'robotiq_2f85': (
        'left_driver_joint',
        'right_driver_joint',
        'left_follower_joint',
        'right_follower_joint',
    ),
}
PROBE_STANDOFF_M = 0.120  # finger-back and low lasers: from the grasp axis
LOW_CLEARANCE_M = 0.003  # the low laser and the curtain: below the lowest finger point
CURTAIN_PITCH_M = 0.001
CURTAIN_HALF_SPAN_M = 0.060
CURTAIN_LENGTH_M = 0.200  # emitter to receiver, along the free axis
CLOSE_S = 1.5
SETTLE_S = 0.5
LOAD_S = 1.0
RELEASE_S = 0.5
SAMPLE_S = 0.01
TOLERANCE_M = 0.005  # criterion v2: grasp, removal and load
# A finger pair whose surfaces are no more than this further apart than at
# the reference is taken to still clamp the object (feasibility analysis only).
CLAMP_OPENING_M = 0.001


@dataclass(frozen=True)
class Probe:
    """A world-fixed ray: origin and unit direction (world frame)."""

    name: str
    origin: tuple[float, float, float]
    direction: tuple[float, float, float]
    description: str


@dataclass(frozen=True)
class Case:
    """A declared check: kinematic poses or a dynamic load."""

    case_id: str
    kind: str  # 'geometry' or 'functional'
    gripper: str
    object_name: str
    # geometry: (label, translation m, rotation deg), each (closing, free, vertical)
    poses: tuple[tuple[str, tuple[float, float, float], tuple[float, float, float]], ...] = ()
    # functional: force N and torque N m in the gripper's (closing, free, vertical) axes
    force: tuple[float, float, float] = (0.0, 0.0, 0.0)
    torque: tuple[float, float, float] = (0.0, 0.0, 0.0)
    note: str = ''


Vector = NDArray[np.float64]


def _triple(values: Sequence[float] | Vector) -> tuple[float, float, float]:
    return (float(values[0]), float(values[1]), float(values[2]))


def world(gripper: str, local: Sequence[float]) -> Vector:
    """Map (closing, free, vertical) components to the world frame."""
    vector = np.zeros(3)
    vector[CLOSING[gripper]] = local[0]
    vector[FREE[gripper]] = local[1]
    vector[2] = local[2]
    return vector


def local(gripper: str, vector: Sequence[float]) -> tuple[float, float, float]:
    """Map a world vector to (closing, free, vertical)."""
    return (
        float(vector[CLOSING[gripper]]),
        float(vector[FREE[gripper]]),
        float(vector[2]),
    )


def probes(gripper: str, low_z: float, width: float) -> list[Probe]:
    """Return the candidate probes of ``gripper`` (``low_z``: below the fingertips)."""
    height = scenes.GRIPPERS[gripper].grasp_height
    result = [
        Probe(
            beam.name,
            beam.position,
            _triple(_beam_direction(beam.quat)),
            'existing bench beam (05B)',
        )
        for beam in retention_sensors.BEAMS[gripper]
    ]
    bottom = retention_sensors.BEAMS[gripper][0]
    mirrored = list(bottom.position)
    mirrored[FREE[gripper]] = -mirrored[FREE[gripper]]
    result.append(
        Probe(
            'laser_bottom_mirror',
            _triple(mirrored),
            _triple(_beam_direction(bottom.quat)),
            'the bottom beam mirrored across the closing plane (tilt about the closing axis)',
        )
    )
    for sign, label in ((1.0, 'pos'), (-1.0, 'neg')):
        result.append(
            Probe(
                f'finger_back_{label}',
                _triple(world(gripper, (sign * PROBE_STANDOFF_M, 0.0, height))),
                _triple(world(gripper, (-sign, 0.0, 0.0))),
                'along the closing axis at the pad height, onto the back of a finger',
            )
        )
        result.append(
            Probe(
                f'object_low_{label}',
                _triple(world(gripper, (sign * PROBE_STANDOFF_M, 0.0, low_z))),
                _triple(world(gripper, (-sign, 0.0, 0.0))),
                'along the closing axis below the fingertips, onto the gripped face',
            )
        )
    diagonal = math.sqrt(0.5)
    result.append(
        Probe(
            'oblique',
            _triple(world(gripper, (0.1 * diagonal, 0.1 * diagonal, height))),
            _triple(world(gripper, (-diagonal, -diagonal, 0.0))),
            'horizontal at the grasp height, 45 degrees between closing and free axes',
        )
    )
    # Break-beam pair placed from the declared width (C04): just outside
    # each gripped face plus the tolerance, below the fingertips.
    for sign, label in ((1.0, 'pos'), (-1.0, 'neg')):
        offset = sign * (width / 2 + TOLERANCE_M)
        result.append(
            Probe(
                f'break_{label}',
                _triple(world(gripper, (offset, CURTAIN_LENGTH_M / 2, low_z))),
                _triple(world(gripper, (0.0, -1.0, 0.0))),
                'through-beam along the free axis, width/2 + 5 mm out, below the fingertips',
            )
        )
    return result


def curtain(gripper: str, low_z: float) -> list[Probe]:
    """Return the light curtain: through-beams along the free axis every millimetre."""
    count = round(2 * CURTAIN_HALF_SPAN_M / CURTAIN_PITCH_M) + 1
    return [
        Probe(
            f'curtain_{i:03d}',
            _triple(
                world(
                    gripper,
                    (-CURTAIN_HALF_SPAN_M + i * CURTAIN_PITCH_M, CURTAIN_LENGTH_M / 2, low_z),
                )
            ),
            _triple(world(gripper, (0.0, -1.0, 0.0))),
            'light-curtain beam',
        )
        for i in range(count)
    ]


def _beam_direction(quat: Sequence[float]) -> list[float]:
    w, x, y, z = quat
    return [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]


def ray(model: mujoco.MjModel, data: mujoco.MjData, probe: Probe) -> tuple[float, str]:
    """Return the distance along ``probe`` to the first non-world geom and its body (-1: none)."""
    geom = np.zeros(1, dtype=np.int32)
    distance = mujoco.mj_ray(
        model,
        data,
        np.array(probe.origin, dtype=float),
        np.array(probe.direction, dtype=float),
        None,
        1,
        0,
        geom,
    )
    if geom[0] < 0:
        return -1.0, ''
    return float(distance), model.body(model.geom_bodyid[geom[0]]).name


class Hold:
    """The hold: an effort-limited position loop on the force actuator (``force_pid``).

    The ROS 2 controller commands the closed position with an effort limit;
    a stiff loop saturated at that limit is its headless equivalent: the
    full hold effort while the fingers are blocked by the object.
    """

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, gripper: str) -> None:
        """Hold ``gripper``'s actuator at its closed target with the hold effort."""
        self.model = model
        self.data = data
        self.index = model.actuator(scenes.GRIPPERS[gripper].actuator).id
        self.effort = HOLD_EFFORT[gripper]
        self.target = CLOSED_CTRL[gripper]
        self.gain = HOLD_GAIN[gripper]

    def step(self, steps: int = 1) -> None:
        """Advance ``steps`` physics steps under the hold."""
        for _ in range(steps):
            error = self.target - float(self.data.actuator_length[self.index])
            command = self.gain * error - 0.05 * self.gain * float(
                self.data.actuator_velocity[self.index]
            )
            self.data.ctrl[self.index] = max(-self.effort, min(self.effort, command))
            mujoco.mj_step(self.model, self.data)


@dataclass
class Grasp:
    """A simulated grasp ready for a check."""

    model: mujoco.MjModel
    data: mujoco.MjData
    object_body: int
    object_qpos: int
    low_z: float
    width: float
    finger_low_z: float
    object_low_z: float
    hold: Hold | None = None


def grasp(gripper: str, object_name: str, directory: Path) -> Grasp:
    """Grasp ``object_name`` headless and return the state on the support."""
    sim = scenes.headless_scene(gripper, object_name, directory, actuation='force_pid')
    model, data = sim.model, sim.data
    hold = Hold(model, data, gripper)
    hold.step(round(CLOSE_S / model.opt.timestep))
    body = model.body('object').id if _has_body(model, 'object') else _free_body(model)
    joint = model.body_jntadr[body]
    spec = scenes.find_object(object_name)
    finger_low = min(_body_low_z(model, data, name) for name in FINGER_BODIES[gripper])
    object_low = float(data.xpos[body][2]) - spec.height / 2
    return Grasp(
        model,
        data,
        body,
        int(model.jnt_qposadr[joint]),
        finger_low - LOW_CLEARANCE_M,
        spec.width,
        finger_low,
        object_low,
        hold,
    )


def _has_body(model: mujoco.MjModel, name: str) -> bool:
    return bool(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) >= 0)


def _free_body(model: mujoco.MjModel) -> int:
    for body in range(model.nbody):
        if model.body_jntnum[body] and model.jnt_type[model.body_jntadr[body]] == 0:
            return body
    raise ValueError('no free body')


def _body_low_z(model: mujoco.MjModel, data: mujoco.MjData, body_name: str) -> float:
    """Return the lowest point of a body's geoms (their world bounding boxes)."""
    body = model.body(body_name).id
    lows = []
    for geom in range(model.ngeom):
        if model.geom_bodyid[geom] != body:
            continue
        centre = model.geom_aabb[geom][:3]
        half = model.geom_aabb[geom][3:]
        rotation = data.geom_xmat[geom].reshape(3, 3)
        corners = [
            data.geom_xpos[geom] + rotation @ (centre + half * np.array(s))
            for s in np.array(np.meshgrid([-1, 1], [-1, 1], [-1, 1])).T.reshape(-1, 3)
        ]
        lows.append(min(c[2] for c in corners))
    return float(min(lows))


def pad_points(gripper: str, model: mujoco.MjModel, data: mujoco.MjData) -> list[float]:
    """Return each finger body's position along the closing axis (simulator; offline only)."""
    return [float(data.xpos[model.body(n).id][CLOSING[gripper]]) for n in FINGER_BODIES[gripper]]


def joints(model: mujoco.MjModel, data: mujoco.MjData, names: Sequence[str]) -> list[float]:
    """Return joint positions."""
    return [float(data.joint(n).qpos[0]) for n in names]


def _rotation(gripper: str, degrees: Sequence[float]) -> Vector:
    """Return the quaternion of rotations about (closing, free, vertical), in that order."""
    quat = np.array([1.0, 0.0, 0.0, 0.0])
    for angle, axis_local in zip(degrees, ((1, 0, 0), (0, 1, 0), (0, 0, 1)), strict=True):
        if not angle:
            continue
        step = np.zeros(4)
        mujoco.mju_axisAngle2Quat(step, world(gripper, axis_local), math.radians(angle))
        result = np.zeros(4)
        mujoco.mju_mulQuat(result, step, quat)
        quat = result
    return quat


def geometry_case(case: Case, directory: Path) -> dict[str, Any]:
    """Run a kinematic check: move the object alone, read every probe."""
    held = grasp(case.gripper, case.object_name, directory)
    model, data = held.model, held.data
    candidates = probes(case.gripper, held.low_z, held.width)
    light = curtain(case.gripper, held.low_z)
    base = data.qpos[held.object_qpos : held.object_qpos + 7].copy()
    mujoco.mj_forward(model, data)
    rest = {p.name: ray(model, data, p) for p in candidates}
    rest_curtain = _curtain_state(model, data, light)
    rows = []
    for label, translation, rotation in case.poses:
        data.qpos[held.object_qpos : held.object_qpos + 3] = base[:3] + world(
            case.gripper, translation
        )
        quat = np.zeros(4)
        mujoco.mju_mulQuat(quat, _rotation(case.gripper, rotation), base[3:])
        data.qpos[held.object_qpos + 3 : held.object_qpos + 7] = quat
        mujoco.mj_kinematics(model, data)
        readings = {p.name: ray(model, data, p) for p in candidates}
        rows.append(
            {
                'pose': label,
                'translation_m': translation,
                'rotation_deg': rotation,
                'centre_displacement_m': float(np.linalg.norm(translation)),
                'change_m': {n: _change(rest[n], readings[n]) for n in readings},
                'hit_body': {n: readings[n][1] for n in readings},
                'curtain': _curtain_summary(rest_curtain, _curtain_state(model, data, light)),
            }
        )
    data.qpos[held.object_qpos : held.object_qpos + 7] = base
    return {
        'case': asdict(case),
        'width_m': held.width,
        'finger_low_z_m': held.finger_low_z,
        'object_low_z_m': held.object_low_z,
        'exposed_below_fingertips_m': held.finger_low_z - held.object_low_z,
        'probes': [asdict(p) for p in candidates],
        'rest': {n: {'distance_m': v[0], 'body': v[1]} for n, v in rest.items()},
        'rest_curtain': _curtain_summary(rest_curtain, rest_curtain),
        'poses': rows,
    }


def _change(rest: tuple[float, str], now: tuple[float, str]) -> float | None:
    if rest[0] < 0 or now[0] < 0:
        return None
    return now[0] - rest[0]


def _curtain_state(model: mujoco.MjModel, data: mujoco.MjData, light: list[Probe]) -> list[bool]:
    return [0 <= ray(model, data, p)[0] <= CURTAIN_LENGTH_M for p in light]


def _curtain_summary(rest: list[bool], now: list[bool]) -> dict[str, Any]:
    """Return the blocked extent along the closing axis (beam offsets, m) and its change."""

    def extent(state: list[bool]) -> tuple[float, float] | None:
        blocked = [i for i, b in enumerate(state) if b]
        if not blocked:
            return None
        return (
            -CURTAIN_HALF_SPAN_M + blocked[0] * CURTAIN_PITCH_M,
            -CURTAIN_HALF_SPAN_M + blocked[-1] * CURTAIN_PITCH_M,
        )

    before, after = extent(rest), extent(now)
    centre_shift = None
    if before and after:
        centre_shift = (after[0] + after[1]) / 2 - (before[0] + before[1]) / 2
    return {
        'blocked_extent_m': after,
        'blocked_beams': sum(now),
        'changed_beams': sum(a != b for a, b in zip(rest, now, strict=True)),
        'edge_midpoint_shift_m': centre_shift,
    }


def functional_case(case: Case, directory: Path) -> dict[str, Any]:
    """Run a dynamic check: remove the support, load the object for LOAD_S, release."""
    held = grasp(case.gripper, case.object_name, directory)
    model, data = held.model, held.data
    candidates = probes(case.gripper, held.low_z, held.width)
    support = model.geom('pedestal').id
    model.geom_contype[support] = 0
    model.geom_conaffinity[support] = 0
    every = max(1, round(SAMPLE_S / model.opt.timestep))
    samples: list[dict[str, Any]] = []

    def run(duration: float, phase: str, wrench: Vector | None) -> None:
        for _ in range(round(duration / model.opt.timestep / every)):
            if wrench is not None:
                data.xfrc_applied[held.object_body] = wrench
            assert held.hold is not None
            held.hold.step(every)
            data.xfrc_applied[held.object_body] = 0.0
            samples.append(_sample(case.gripper, held, phase, candidates))

    samples.append(_sample(case.gripper, held, 'grasped', candidates))
    run(SETTLE_S, 'settle', None)
    wrench = np.concatenate([world(case.gripper, case.force), world(case.gripper, case.torque)])
    run(LOAD_S, 'load', wrench)
    run(RELEASE_S, 'after', None)
    return {
        'case': asdict(case),
        'width_m': held.width,
        'exposed_below_fingertips_m': held.finger_low_z - held.object_low_z,
        'probes': [asdict(p) for p in candidates],
        'samples': samples,
        'summary': summarise(case.gripper, samples),
    }


def _sample(gripper: str, held: Grasp, phase: str, candidates: list[Probe]) -> dict[str, Any]:
    model, data = held.model, held.data
    position = data.xpos[held.object_body]
    quat = data.xquat[held.object_body]
    return {
        't': float(data.time),
        'phase': phase,
        'observed_joints': joints(model, data, OBSERVED_JOINTS[gripper]),
        'probes': {p.name: ray(model, data, p)[0] for p in candidates},
        # Offline only: the simulator's view (evaluator, diagnostics).
        'offline': {
            'object_position': local(gripper, position),
            'object_quat': [float(v) for v in quat],
            'pads_closing': pad_points(gripper, model, data),
            'mechanism_joints': joints(model, data, MECHANISM_JOINTS[gripper]),
        },
    }


def tilt_deg(q0: Sequence[float], q1: Sequence[float]) -> float:
    """Return the rotation angle between two orientations (degrees)."""
    relative = np.zeros(4)
    inverse = np.zeros(4)
    mujoco.mju_negQuat(inverse, np.array(q0, dtype=float))
    mujoco.mju_mulQuat(relative, np.array(q1, dtype=float), inverse)
    return math.degrees(2 * math.acos(min(1.0, abs(float(relative[0])))))


def summarise(gripper: str, samples: list[dict[str, Any]]) -> dict[str, Any]:
    """Return the load-phase extremes of each quantity relative to the end of the settle."""
    reference = next(s for s in reversed(samples) if s['phase'] in ('settle', 'grasped'))
    loaded = [s for s in samples if s['phase'] in ('load', 'after')]

    def peak(values: list[float]) -> float:
        return max(values, key=abs) if values else 0.0

    p0 = np.array(reference['offline']['object_position'])
    rows: dict[str, Any] = {
        'object_closing_m': peak([s['offline']['object_position'][0] - p0[0] for s in loaded]),
        'object_free_m': peak([s['offline']['object_position'][1] - p0[1] for s in loaded]),
        'object_vertical_m': peak([s['offline']['object_position'][2] - p0[2] for s in loaded]),
        'object_centre_m': max(
            float(np.linalg.norm(np.array(s['offline']['object_position']) - p0)) for s in loaded
        ),
        'object_rotation_deg': max(
            tilt_deg(reference['offline']['object_quat'], s['offline']['object_quat'])
            for s in loaded
        ),
    }
    pads0 = reference['offline']['pads_closing']
    rows['pad_common_mode_m'] = peak(
        [
            (s['offline']['pads_closing'][0] + s['offline']['pads_closing'][1]) / 2
            - (pads0[0] + pads0[1]) / 2
            for s in loaded
        ]
    )
    rows['pad_gap_change_m'] = peak(
        [
            abs(s['offline']['pads_closing'][0] - s['offline']['pads_closing'][1])
            - abs(pads0[0] - pads0[1])
            for s in loaded
        ]
    )
    j0 = reference['observed_joints']
    rows['observed_joint_change'] = [
        peak([s['observed_joints'][i] - j0[i] for s in loaded]) for i in range(len(j0))
    ]
    if gripper == 'franka_hand':
        rows['joint_asymmetry_m'] = peak(
            [(s['observed_joints'][0] - s['observed_joints'][1]) - (j0[0] - j0[1]) for s in loaded]
        )
        rows['joint_aperture_change_m'] = peak(
            [(s['observed_joints'][0] + s['observed_joints'][1]) - (j0[0] + j0[1]) for s in loaded]
        )
    m0 = reference['offline']['mechanism_joints']
    rows['mechanism_joint_change'] = [
        peak([s['offline']['mechanism_joints'][i] - m0[i] for s in loaded]) for i in range(len(m0))
    ]
    rows['probe_change_m'] = {}
    rows['break_beams'] = {}
    for name, value0 in reference['probes'].items():
        if name.startswith('break_'):
            states = [0 <= s['probes'][name] <= CURTAIN_LENGTH_M for s in loaded]
            rows['break_beams'][name] = {
                'blocked_at_reference': 0 <= value0 <= CURTAIN_LENGTH_M,
                'blocked_samples': sum(states),
                'samples': len(states),
            }
            continue
        values = [s['probes'][name] for s in loaded]
        valid = [v - value0 for v in values if v >= 0 and value0 >= 0]
        rows['probe_change_m'][name] = {
            'peak': peak(valid),
            'invalid_samples': sum(v < 0 for v in values),
            'reference_m': value0,
        }
    rows['lost'] = bool(abs(rows['object_vertical_m']) > 0.05 or rows['object_centre_m'] > 0.05)
    rows['estimators'] = estimators(reference, loaded)
    return rows


def pair_change(
    sample: dict[str, Any], reference: dict[str, Any], prefix: str
) -> tuple[float, float] | None:
    """
    Return a closing-axis pair's (half-difference, opening) relative to the reference.

    Both lasers look inward along the closing axis: a surface moving
    towards ``+closing`` shortens ``{prefix}_pos`` and lengthens
    ``{prefix}_neg``. The half-difference is the motion of the midpoint of
    the two surfaces; ``opening`` is how much further apart they are.
    """
    names = (f'{prefix}_pos', f'{prefix}_neg')
    values = [sample['probes'][n] for n in names] + [reference['probes'][n] for n in names]
    if min(values) < 0:
        return None
    pos = sample['probes'][names[0]] - reference['probes'][names[0]]
    neg = sample['probes'][names[1]] - reference['probes'][names[1]]
    return (neg - pos) / 2, -(neg + pos)


def estimators(reference: dict[str, Any], loaded: list[dict[str, Any]]) -> dict[str, Any]:
    """Return each closing-axis estimator's worst error against the simulator (offline)."""
    low_errors, finger_errors, openings = [], [], []
    low_valid = finger_valid = 0
    for sample in loaded:
        true = sample['offline']['object_position'][0] - reference['offline']['object_position'][0]
        low = pair_change(sample, reference, 'object_low')
        if low is not None:
            low_valid += 1
            low_errors.append(abs(low[0] - true))
        finger = pair_change(sample, reference, 'finger_back')
        if finger is not None:
            finger_valid += 1
            openings.append(finger[1])
            if finger[1] <= CLAMP_OPENING_M:
                finger_errors.append(abs(finger[0] - true))
    return {
        'samples': len(loaded),
        'object_low_pair_valid': low_valid,
        'object_low_pair_max_error_m': max(low_errors, default=None),
        'finger_pair_valid': finger_valid,
        'finger_pair_clamped': len(finger_errors),
        'finger_pair_clamped_max_error_m': max(finger_errors, default=None),
        'finger_pair_opening_range_m': [min(openings), max(openings)] if openings else None,
    }


# ---------------------------------------------------------------- declarations

GEOMETRY_POSES: tuple[tuple[str, tuple[float, float, float], tuple[float, float, float]], ...] = (
    ('closing_+2mm', (0.002, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ('closing_-2mm', (-0.002, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ('closing_+5mm', (0.005, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ('closing_-5mm', (-0.005, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ('closing_+8mm', (0.008, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ('free_+5mm', (0.0, 0.005, 0.0), (0.0, 0.0, 0.0)),
    ('down_5mm', (0.0, 0.0, -0.005), (0.0, 0.0, 0.0)),
    ('combined_4mm_3axes', (0.004, 0.004, -0.004), (0.0, 0.0, 0.0)),
    ('combined_3mm_3axes', (0.003, 0.003, -0.003), (0.0, 0.0, 0.0)),
    ('tilt_5deg_about_closing', (0.0, 0.0, 0.0), (5.0, 0.0, 0.0)),
    ('tilt_10deg_about_closing', (0.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
    ('tilt_5deg_about_free', (0.0, 0.0, 0.0), (0.0, 5.0, 0.0)),
    ('yaw_10deg', (0.0, 0.0, 0.0), (0.0, 0.0, 10.0)),
    ('tilt_10deg_and_closing_+3mm', (0.003, 0.0, 0.0), (10.0, 0.0, 0.0)),
)
# Declared before any run: shapes and widths spanning each gripper's
# development objects (no reserved object).
FEASIBILITY_OBJECTS = {
    'franka_hand': (
        'box_s030_h050_m0080_f100',
        'box_s050_h050_m0080_f050',
        'cyl_s040_h060_m0050_f100',
        'cylinder_d70',
        'diag_s030_h050_m0100_f080',
        'sph_s040_h040_m0100_f080',
    ),
    'robotiq_2f85': (
        'box_s030_h050_m0080_f100',
        'box_s050_h050_m0080_f050',
        'cyl_s040_h060_m0050_f100',
        'cylinder_d30',
        'diag_s030_h050_m0100_f080',
        'sph_s040_h040_m0100_f080',
    ),
}
FUNCTIONAL_LOADS: tuple[
    tuple[str, tuple[float, float, float], tuple[float, float, float]], ...
] = (
    ('none', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ('closing_+20n', (20.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ('closing_+40n', (40.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ('closing_-40n', (-40.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ('tilt_0p25nm', (0.0, 0.0, -5.0), (0.25, 0.0, 0.0)),
)


def cases(objects: dict[str, Sequence[str]] | None = None) -> list[Case]:
    """Return the declared feasibility cases."""
    chosen = objects or FEASIBILITY_OBJECTS
    result = []
    for gripper, names in chosen.items():
        for name in names:
            result.append(
                Case(f'geometry/{gripper}/{name}', 'geometry', gripper, name, GEOMETRY_POSES)
            )
            for label, force, torque in FUNCTIONAL_LOADS:
                result.append(
                    Case(
                        f'functional/{gripper}/{name}/{label}',
                        'functional',
                        gripper,
                        name,
                        force=force,
                        torque=torque,
                    )
                )
    return result


def exposure(gripper: str, object_name: str, directory: Path) -> dict[str, Any]:
    """Return how far the held object reaches below the fingertips (m) and what the pairs see."""
    held = grasp(gripper, object_name, directory)
    mujoco.mj_forward(held.model, held.data)
    low = {
        p.name: ray(held.model, held.data, p)
        for p in probes(gripper, held.low_z, held.width)
        if p.name.startswith(('object_low', 'finger_back'))
    }
    return {
        'gripper': gripper,
        'object': object_name,
        'width_m': held.width,
        'exposed_below_fingertips_m': held.finger_low_z - held.object_low_z,
        'hits': {n: {'distance_m': v[0], 'body': v[1]} for n, v in low.items()},
    }


def development_objects() -> set[str]:
    """Return the development split of scenario set v2, exclusions removed."""
    scenarios = experimental_scenarios.load_scenarios(
        experimental_scenarios.DEFAULT_FILE.with_name('experimental_scenarios_v2.yaml')
    )
    return {o for o in scenarios.splits['development'] if o not in scenarios.exclusions}


def main(argv: Sequence[str] | None = None) -> int:
    """Run the declared cases and write one JSON file per kind."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--output', type=Path, default=OUTPUT)
    parser.add_argument('--samples', action='store_true', help='keep functional time series')
    args = parser.parse_args(argv)
    allowed = development_objects()
    declared = cases()
    if any(c.object_name not in allowed for c in declared):
        raise SystemExit('a feasibility object is not a development object')
    results: dict[str, list[dict[str, Any]]] = {'geometry': [], 'functional': [], 'exposure': []}
    with tempfile.TemporaryDirectory() as directory:
        for gripper in FEASIBILITY_OBJECTS:
            for name in sorted(allowed):
                results['exposure'].append(exposure(gripper, name, Path(directory)))
        for case in declared:
            if case.kind == 'geometry':
                results['geometry'].append(geometry_case(case, Path(directory)))
            else:
                row = functional_case(case, Path(directory))
                if not args.samples:
                    row.pop('samples')
                results['functional'].append(row)
            print(case.case_id, flush=True)
    args.output.mkdir(parents=True, exist_ok=True)
    for kind, rows in results.items():
        (args.output / f'{kind}.json').write_text(
            json.dumps({'schema': SCHEMA, 'kind': kind, 'results': rows}, indent=1) + '\n'
        )
    return 0


if __name__ == '__main__':
    sys.exit(main())

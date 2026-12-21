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

"""Tests of the EXPERIMENTAL closing-axis bench lasers (05D C06)."""

from __future__ import annotations

import math
from pathlib import Path

from grasping_simulation import closing_axis_sensors, retention_sensors, scenes
import mujoco
import numpy as np
import pytest

BOX = 'box_s050_h050_m0080_f050'  # 50 mm wide
GRIPPERS = ('franka_hand', 'robotiq_2f85')


def _model(gripper: str, directory: Path) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Return the force-actuated scene with both bench beam sets, fingers open."""
    path = scenes.write_scene(
        gripper, BOX, directory, None, 'force_pid', bench_sensors=True, closing_sensors=True
    )
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    for joint, position in scenes.GRIPPERS[gripper].open_positions:
        data.joint(joint).qpos[0] = position
    mujoco.mj_forward(model, data)
    return model, data


def _site_names(model: mujoco.MjModel) -> set[str]:
    return {model.site(i).name for i in range(model.nsite)}


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_disabled_by_default(gripper: str, tmp_path: Path) -> None:
    """No scene has the candidate beams unless asked; they need the 05B bench."""
    default = scenes.scene_xml(gripper, BOX)
    bench = scenes.scene_xml(gripper, BOX, bench_sensors=True)
    for beam in closing_axis_sensors.BEAMS[gripper]:
        assert beam.site() not in default
        assert beam.site() not in bench
    with pytest.raises(ValueError, match='needs bench_sensors'):
        scenes.scene_xml(gripper, BOX, closing_sensors=True)
    model, _ = _model(gripper, tmp_path)
    names = _site_names(model)
    assert {b.site() for b in closing_axis_sensors.all_beams(gripper)} <= names


def test_05b_beams_unchanged() -> None:
    """The 05B bench beams keep their declared poses and calibration."""
    assert retention_sensors.CALIBRATION_VERSION == 'bench-laser-calibration/1'
    assert retention_sensors.BEAMS['franka_hand'][0].position == (0.010, 0.0, 0.020)
    assert retention_sensors.BEAMS['robotiq_2f85'][0].position == (0.0, 0.010, 0.020)
    assert [b.name for b in retention_sensors.BEAMS['franka_hand']] == [
        'laser_bottom',
        'laser_side',
    ]


def test_pair_geometry() -> None:
    """The Franka pair is collinear on the closing axis and points at the grasp axis."""
    pos, neg = (
        {b.name: b for b in closing_axis_sensors.BEAMS['franka_hand']}[n]
        for n in closing_axis_sensors.PAIRS['franka_hand']
    )
    assert pos.position == (0.0, closing_axis_sensors.CLOSING_STANDOFF_M, pos.position[2])
    assert neg.position == (0.0, -closing_axis_sensors.CLOSING_STANDOFF_M, pos.position[2])
    assert closing_axis_sensors.beam_direction(pos) == pytest.approx((0.0, -1.0, 0.0))
    assert closing_axis_sensors.beam_direction(neg) == pytest.approx((0.0, 1.0, 0.0))
    assert 'robotiq_2f85' not in closing_axis_sensors.PAIRS


def test_plane_below_the_fingers_over_their_range(tmp_path: Path) -> None:
    """The Franka fingers never reach the pair's plane, open to closed."""
    model, data = _model('franka_hand', tmp_path)
    bodies = [model.body(n).id for n in ('left_finger', 'right_finger')]
    lowest = math.inf
    for opening in np.linspace(0.0, 0.04, 9):
        data.joint('finger_joint1').qpos[0] = opening
        data.joint('finger_joint2').qpos[0] = opening
        mujoco.mj_kinematics(model, data)
        for geom in range(model.ngeom):
            if model.geom_bodyid[geom] not in bodies:
                continue
            rotation = data.geom_xmat[geom].reshape(3, 3)
            centre = data.geom_xpos[geom] + rotation @ model.geom_aabb[geom][:3]
            reach = float(np.abs(rotation[2]) @ model.geom_aabb[geom][3:])
            lowest = min(lowest, float(centre[2]) - reach)
    plane = closing_axis_sensors.CLOSING_PLANE_M
    assert lowest == pytest.approx(closing_axis_sensors.FRANKA_FINGER_LOW_M, abs=5e-4)
    assert lowest - plane >= closing_axis_sensors.PLANE_CLEARANCE_M - 5e-4


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_readings_at_rest(gripper: str, tmp_path: Path) -> None:
    """At rest the pair reads the gripped faces and the mirror reads the bottom face."""
    _, data = _model(gripper, tmp_path)
    reading = {
        b.name: float(data.sensor(b.sensor()).data[0])
        for b in closing_axis_sensors.all_beams(gripper)
    }
    assert reading['laser_bottom_mirror'] == pytest.approx(reading['laser_bottom'], abs=1e-6)
    if gripper == 'franka_hand':
        expected = closing_axis_sensors.CLOSING_STANDOFF_M - 0.025
        assert reading['closing_low_pos'] == pytest.approx(expected, abs=1e-6)
        assert reading['closing_low_neg'] == pytest.approx(expected, abs=1e-6)


def test_headless_bench_records(tmp_path: Path) -> None:
    """Records follow the observation schema, at 100 Hz, reproducibly per seed."""

    def run(seed: int) -> list[dict[str, object]]:
        model, data = _model('franka_hand', tmp_path)
        bench = closing_axis_sensors.HeadlessBench(model, data, 'franka_hand', 'trial', seed)
        for _ in range(round(0.1 / model.opt.timestep)):
            bench.sample()
            mujoco.mj_step(model, data)
        return bench.records

    first, again, other = run(1), run(1), run(2)
    assert first == again
    assert first != other
    beams = closing_axis_sensors.all_beams('franka_hand')
    assert len(first) == 10 * len(beams)
    record = first[0]
    assert record['schema'] == 'independent-sensor-observation/1'
    assert record['provenance'] == f'simulated:{retention_sensors.SENSOR_MODEL_VERSION}'
    stamps = sorted({float(r['stamp']) for r in first})  # type: ignore[arg-type]
    assert np.diff(stamps) == pytest.approx(0.01, abs=1e-6)
    for row in first:
        delay = float(row['published']) - float(row['stamp'])  # type: ignore[arg-type]
        assert delay == pytest.approx(0.005)
        name = str(row['sensor_id']).rsplit('/', 1)[1]
        assert row['calibration_version'] == closing_axis_sensors.calibration_version(name)
    assert {r['calibration_version'] for r in first} == {
        retention_sensors.CALIBRATION_VERSION,
        closing_axis_sensors.CALIBRATION_VERSION,
    }


def test_object_gone_is_seen_through_the_rays_only(tmp_path: Path) -> None:
    """Without the object the pair has no return: the bench reads rays, not poses."""
    model, data = _model('franka_hand', tmp_path)
    data.joint('object_joint').qpos[:3] = (5.0, 5.0, 0.5)
    mujoco.mj_forward(model, data)
    bench = closing_axis_sensors.HeadlessBench(model, data, 'franka_hand', 'trial', 0)
    bench.sample()
    validity = {str(r['sensor_id']).rsplit('/', 1)[1]: r['validity'] for r in bench.records}
    assert validity['closing_low_pos'] in {'no_return', 'out_of_range'}
    assert validity['closing_low_neg'] in {'no_return', 'out_of_range'}

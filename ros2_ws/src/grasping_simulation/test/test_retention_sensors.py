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

"""Tests of the EXPERIMENTAL bench laser sensors and their model (05B C06)."""

from __future__ import annotations

import math
from pathlib import Path
import random

from grasping_simulation import observations, retention_sensors, scenes
from grasping_simulation.retention_sensor_node import observation_topic, raw_topic
import mujoco
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
MODEL = retention_sensors.LaserModel()
OBJECT = 'cylinder_d30'


def _scene_xml(gripper: str, *, bench_sensors: bool = False) -> str:
    return scenes.scene_xml(
        gripper,
        OBJECT,
        actuation='force_pid',
        removable_support=True,
        support='anchored',
        bench_sensors=bench_sensors,
    )


def _write_scene(gripper: str, directory: Path, *, bench_sensors: bool = False) -> Path:
    return scenes.write_scene(
        gripper,
        OBJECT,
        directory,
        actuation='force_pid',
        removable_support=True,
        support='anchored',
        bench_sensors=bench_sensors,
    )


def _readings(gripper: str, directory: Path) -> dict[str, float]:
    path = _write_scene(gripper, directory, bench_sensors=True)
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    readings = {}
    for index in range(model.nsensor):
        if model.sensor_type[index] == mujoco.mjtSensor.mjSENS_RANGEFINDER:
            readings[model.sensor(index).name] = float(data.sensordata[model.sensor_adr[index]])
    return readings


def test_grasp_heights_agree_with_the_scenes() -> None:
    for gripper, height in retention_sensors.GRASP_HEIGHTS.items():
        assert scenes.GRIPPERS[gripper].grasp_height == pytest.approx(height)
    assert set(retention_sensors.BEAMS) == set(scenes.GRIPPERS)


def test_default_scene_has_no_bench_sensors() -> None:
    for gripper in scenes.GRIPPERS:
        text = _scene_xml(gripper)
        assert 'rangefinder' not in text
        assert 'bench_laser' not in text
        assert text != _scene_xml(gripper, bench_sensors=True)


def test_bench_scene_file_name_is_distinct(tmp_path: Path) -> None:
    plain = _write_scene('franka_hand', tmp_path)
    bench = _write_scene('franka_hand', tmp_path, bench_sensors=True)
    assert plain != bench
    assert bench.name.endswith('_bench_sensors.xml')


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
def test_rest_readings_see_the_object(gripper: str, tmp_path: Path) -> None:
    """At rest both rays end on the object, within the sensors' range."""
    readings = _readings(gripper, tmp_path)
    assert set(readings) == {beam.sensor() for beam in retention_sensors.BEAMS[gripper]}
    grasp_object = scenes.OBJECTS[OBJECT]
    # The side beam starts 100 mm from the grasp axis and ends on the surface.
    assert readings['laser_side-0'] == pytest.approx(0.100 - grasp_object.width / 2, abs=1e-4)
    # The bottom beam starts 20 mm above the floor and ends on the base.
    base = scenes.GRIPPERS[gripper].grasp_height - grasp_object.height / 2
    assert readings['laser_bottom-0'] == pytest.approx(base - 0.020, abs=1e-4)
    for value in readings.values():
        assert MODEL.range_min_m <= value <= MODEL.range_max_m


def test_beams_are_on_the_free_axis() -> None:
    """No beam lies along an axis a finger moves on (Franka y, Robotiq x)."""
    closing = {'franka_hand': 1, 'robotiq_2f85': 0}
    for gripper, beams in retention_sensors.BEAMS.items():
        for beam in beams:
            assert beam.position[closing[gripper]] == 0.0


def test_sensor_ids_are_valid_observation_ids() -> None:
    for gripper, beams in retention_sensors.BEAMS.items():
        for beam in beams:
            assert (
                retention_sensors.sensor_id(gripper, beam.name) == f'bench/{gripper}/{beam.name}'
            )


def test_valid_measurement_is_quantised_and_close() -> None:
    rng = random.Random(1)
    for _ in range(200):
        measurement = MODEL.measure(0.1, rng)
        if measurement.validity != 'valid':
            assert measurement.validity == 'dropout'
            continue
        steps = measurement.value / MODEL.resolution_m
        assert steps == pytest.approx(round(steps), abs=1e-6)
        assert abs(measurement.value - 0.1) < 6 * MODEL.uncertainty_m
        assert measurement.uncertainty == pytest.approx(MODEL.uncertainty_m)


@pytest.mark.parametrize(
    ('ray', 'validity'),
    [(-1.0, 'no_return'), (math.nan, 'no_return'), (0.04, 'out_of_range'), (0.2, 'out_of_range')],
)
def test_invalid_rays(ray: float, validity: str) -> None:
    measurement = MODEL.measure(ray, random.Random(0))
    assert measurement.validity == validity
    assert math.isnan(measurement.value)
    assert math.isnan(measurement.uncertainty)


def test_dropout_rate_matches_the_model() -> None:
    rng = random.Random(7)
    samples = [MODEL.measure(0.1, rng).validity for _ in range(20000)]
    rate = samples.count('dropout') / len(samples)
    assert rate == pytest.approx(MODEL.dropout, abs=0.002)


def test_noise_matches_the_declared_sd() -> None:
    rng = random.Random(3)
    values = [
        m.value for m in (MODEL.measure(0.1, rng) for _ in range(20000)) if m.validity == 'valid'
    ]
    mean = sum(values) / len(values)
    sd = math.sqrt(sum((v - mean) ** 2 for v in values) / (len(values) - 1))
    assert sd == pytest.approx(MODEL.noise_sd_m, rel=0.05)
    assert abs(mean - 0.1 - MODEL.linearity_error(0.1)) < 5e-6


def test_uncertainty_covers_noise_linearity_and_resolution() -> None:
    assert MODEL.uncertainty_m >= MODEL.noise_sd_m
    assert MODEL.uncertainty_m < 0.0005  # the C01 requirement


def test_seeded_streams_are_reproducible_and_distinct() -> None:
    def stream(seed: int, beam: str) -> list[float]:
        rng = retention_sensors.seeded(seed, 'franka_hand', beam)
        return [MODEL.measure(0.1, rng).value for _ in range(20)]

    first = stream(4, 'laser_side')
    assert first == pytest.approx(stream(4, 'laser_side'), nan_ok=True)
    assert first != pytest.approx(stream(5, 'laser_side'), nan_ok=True)
    assert first != pytest.approx(stream(4, 'laser_bottom'), nan_ok=True)


def test_model_record_declares_every_assumption() -> None:
    record = MODEL.to_record()
    for key in (
        'range_min_m',
        'range_max_m',
        'noise_sd_m',
        'resolution_m',
        'rate_hz',
        'latency_s',
        'dropout',
        'version',
    ):
        assert key in record


def test_plugin_configuration_matches_the_node_topics() -> None:
    config = yaml.safe_load((PACKAGE / 'config' / 'bench_sensor_plugins.yaml').read_text())
    plugin = config['mujoco_ros2_control_node']['ros__parameters']['mujoco_plugins'][
        'rangefinder_lidar_plugin'
    ]
    assert plugin['lidar_publish_rate'] == retention_sensors.RATE_HZ
    names = {beam.name for beams in retention_sensors.BEAMS.values() for beam in beams}
    for name in names:
        topic = plugin[name]['laserscan_topic']
        assert topic == raw_topic(name)
        assert observations.is_sensor_model_topic(topic)
        assert plugin[name]['min_angle'] == plugin[name]['max_angle']


def test_topics_are_not_policy_or_evaluator_topics() -> None:
    for beam in ('laser_bottom', 'laser_side'):
        for topic in (raw_topic(beam), observation_topic(beam)):
            assert not observations.is_evaluator_topic(topic)
            assert topic not in observations.POLICY_INTERFACES
        assert not observations.is_sensor_model_topic(observation_topic(beam))


# -- the operator camera (05B C09, EXPERIMENTAL) -----------------------------------


@pytest.mark.parametrize('gripper', ['franka_hand', 'robotiq_2f85'])
def test_operator_view_adds_one_camera_and_changes_nothing_else(
    gripper: str, tmp_path: Path
) -> None:
    plain = scenes.write_scene(gripper, OBJECT, tmp_path, actuation='force_pid')
    viewed = scenes.write_scene(
        gripper, OBJECT, tmp_path, actuation='force_pid', operator_view=True
    )
    assert plain != viewed and '_operator_view' in viewed.name
    assert scenes.OPERATOR_CAMERA not in plain.read_text(encoding='utf-8')
    a = mujoco.MjModel.from_xml_path(str(plain))
    b = mujoco.MjModel.from_xml_path(str(viewed))
    assert (a.nbody, a.ngeom, a.njnt, a.nu, a.nsensor) == (
        b.nbody,
        b.ngeom,
        b.njnt,
        b.nu,
        b.nsensor,
    )
    assert b.ncam == a.ncam + 1
    index = b.camera(scenes.OPERATOR_CAMERA).id
    assert tuple(int(v) for v in b.cam_resolution[index]) == scenes.OPERATOR_CAMERA_RESOLUTION


def test_operator_view_plugin_streams_only_the_operator_camera() -> None:
    data = yaml.safe_load((PACKAGE / 'config' / 'operator_view_plugins.yaml').read_text())
    text = yaml.safe_dump(data)
    assert scenes.OPERATOR_CAMERA in text and '/operator_view/color' in text
    assert 'evaluator' not in text and '/policy' not in text


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
@pytest.mark.parametrize('beam', ['laser_bottom', 'laser_side'])
def test_an_occluder_blocks_only_its_beam(gripper: str, beam: str, tmp_path: Path) -> None:
    """The 05C fault injection: the occluded beam sees the plate, the other the object."""
    clear = _readings(gripper, tmp_path / 'clear')
    path = scenes.write_scene(
        gripper,
        OBJECT,
        tmp_path / 'occluded',
        actuation='force_pid',
        removable_support=True,
        support='anchored',
        bench_sensors=True,
        bench_occluder=beam,
    )
    assert path.name.endswith(f'_occluded_{beam}.xml')
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    plate = retention_sensors.OCCLUDER_DISTANCE_M - retention_sensors.OCCLUDER_HALF_SIZE_M[2]
    for other in retention_sensors.BEAMS[gripper]:
        reading = float(data.sensor(other.sensor()).data[0])
        expected = plate if other.name == beam else clear[other.sensor()]
        assert reading == pytest.approx(expected, abs=1e-4)
    # The plate occludes light only: no contact with the object or the gripper.
    geom = model.geom(f'bench_occluder_{beam}')
    assert (int(geom.contype[0]), int(geom.conaffinity[0])) == (0, 0)


def test_an_occluder_needs_the_bench_and_a_known_beam() -> None:
    with pytest.raises(ValueError, match='needs bench_sensors'):
        scenes.scene_xml('franka_hand', OBJECT, bench_occluder='laser_side')
    with pytest.raises(ValueError, match='no bench beam'):
        retention_sensors.occluder_element('franka_hand', 'laser_top')
    assert 'occluder' not in _scene_xml('franka_hand', bench_sensors=True)

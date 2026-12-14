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
Experimental bench laser displacement sensors and their sensor model (05B C06).

**Experimental, disabled by default.** The recommended minimum sensing
configuration of docs/architecture/outcome-sensing-investigation.md: two
single-point laser displacement sensors fixed to each gripper's bench.
The simulation provides them only with ``experimental_sensing:=true``
(simulation.launch.py); every other launch, scene and result is
unchanged.

Geometry (``BEAMS``, world frame; the gripper is fixed to the world):

- ``laser_bottom``: upward from 20 mm above the floor, 10 mm off the
  support axis along the axis no finger covers (Franka x, Robotiq y);
- ``laser_side``: horizontal at the grasp height, 100 mm from the grasp
  point along that axis, pointing at it.

How a measurement is made:

1. **Ray** (MuJoCo): a ``rangefinder`` sensor on a world-fixed site gives
   the distance along the beam to the nearest surface of any other body,
   or no hit. This is the physical path: fingers, the support, a falling
   object or the gripper behind it are seen as whatever surface the beam
   meets. mujoco_ros2_control's ``RangefinderLidarPlugin`` publishes it,
   at ``RATE_HZ``, on a sensor-model-internal topic
   (``observations.SENSOR_MODEL_NAMESPACE``) that no application reads.
2. **Sensor model** (``LaserModel.measure``, run by
   ``retention_sensor_node``): the ideal distance becomes a measurement
   with the declared characteristics below, and only that is published,
   as ``grasping_interfaces/msg/SensorObservation`` under
   ``observations.EXPERIMENTAL_SENSING_NAMESPACE``.

Sensor model ``laser-displacement-model/1``. **Every number is an
assumption** for a triangulation laser displacement sensor of this class,
chosen conservatively; none is the datasheet of a selected product:

- measuring range: 50-150 mm. A 100 mm span around a 100 mm standoff
  covers every development object's surfaces (optical geometry study,
  65-121 mm).
- noise: 0.05 mm, Gaussian, 1 sd, independent per sample. The class
  repeats better; surface effects dominate.
- resolution: 0.01 mm (quantisation of the output).
- linearity: +/-0.1 mm, a smooth systematic error over the span
  (0.1 % of the span); it largely cancels in a displacement measured
  near the reference.
- dropouts: 0.5 % of samples, independent; lost returns. Dark,
  transparent and glossy surfaces are not modelled otherwise.
- rate: 100 Hz delivered. The internal rate of the class is higher;
  100 Hz is what reaches the monitor.
- latency: 5 ms from measurement to publication (processing plus
  transport); samples keep their measurement time.
- outside the range: ``out_of_range`` (a surface beyond 150 mm, such as
  the gripper behind a lost object, or nearer than 50 mm).
- no surface: ``no_return``.

The reported uncertainty (1 sd) combines noise s, quantisation q and
linearity L (as a uniform error): ``sqrt(s**2 + q**2/12 + L**2/3)``, about
0.076 mm. The
noise generator is seeded per run and sensor, so a run is reproducible.

Calibration ``bench-laser-calibration/1``: the beam poses below, as a bench
would be verified with a gauge block, and the range calibration of the
model. Observations are distances along the beam; displacement is the
monitor's business (relative to a reference it takes itself).

Not modelled: surface colour and finish beyond dropouts, spot size on
edges, multiple reflections, temperature drift, vibration of the bench.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
import random

SENSOR_MODEL_VERSION = 'laser-displacement-model/1'
CALIBRATION_VERSION = 'bench-laser-calibration/1'
RATE_HZ = 100.0
# Rotation taking a site's z axis to -x and to -y (w, x, y, z).
_TO_MINUS_X = (math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0)
_TO_MINUS_Y = (math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0)
_UP = (1.0, 0.0, 0.0, 0.0)
# Grasp heights (scenes.GRIPPERS), repeated here so that this module needs
# neither the scenes nor MuJoCo; a test checks they agree.
GRASP_HEIGHTS = {'franka_hand': 0.147, 'robotiq_2f85': 0.158}


@dataclass(frozen=True)
class Beam:
    """A bench laser: its name, world position and the rotation of its beam (site z)."""

    name: str
    position: tuple[float, float, float]
    quat: tuple[float, float, float, float]

    def site(self) -> str:
        """Return the MuJoCo site name."""
        return f'bench_{self.name}'

    def sensor(self) -> str:
        """Return the MuJoCo sensor name (the plugin groups ``<lidar>-<index>``)."""
        return f'{self.name}-0'


def _beams(free_axis: str, height: float) -> tuple[Beam, Beam]:
    if free_axis == 'x':
        return (
            Beam('laser_bottom', (0.010, 0.0, 0.020), _UP),
            Beam('laser_side', (0.100, 0.0, height), _TO_MINUS_X),
        )
    return (
        Beam('laser_bottom', (0.0, 0.010, 0.020), _UP),
        Beam('laser_side', (0.0, 0.100, height), _TO_MINUS_Y),
    )


# The free axis: Franka closes along y, Robotiq along x.
BEAMS: dict[str, tuple[Beam, Beam]] = {
    'franka_hand': _beams('x', GRASP_HEIGHTS['franka_hand']),
    'robotiq_2f85': _beams('y', GRASP_HEIGHTS['robotiq_2f85']),
}


def sensor_id(gripper: str, beam: str) -> str:
    """Return the observation's sensor id."""
    return f'bench/{gripper}/{beam}'


def mjcf_elements(gripper: str) -> tuple[str, str]:
    """Return the MJCF sites (worldbody) and rangefinder sensors of ``gripper``'s bench."""
    if gripper not in BEAMS:
        raise ValueError(f'no bench sensors for {gripper!r}')
    sites = []
    sensors = []
    for beam in BEAMS[gripper]:
        position = ' '.join(f'{v:g}' for v in beam.position)
        quat = ' '.join(f'{v:.12g}' for v in beam.quat)
        sites.append(f'<site name="{beam.site()}" pos="{position}" quat="{quat}" size="0.002"/>')
        sensors.append(f'<rangefinder name="{beam.sensor()}" site="{beam.site()}" data="dist"/>')
    return '\n    '.join(sites), '\n    '.join(sensors)


# EXPERIMENTAL fault injection for the targeted sensor validation (05C):
# a small opaque plate across one beam, ``OCCLUDER_DISTANCE_M`` from its
# sensor, in place from the start of the run, as a cable or a tool left in
# the beam path would be. It has no contact (it occludes light, it does
# not hold the object) and changes nothing else; no other run has one.
OCCLUDER_DISTANCE_M = 0.060
OCCLUDER_HALF_SIZE_M = (0.008, 0.008, 0.001)


def occluder_element(gripper: str, beam_name: str) -> str:
    """Return the MJCF geom of an occluder across ``beam_name`` of ``gripper``'s bench."""
    beams = {beam.name: beam for beam in BEAMS.get(gripper, ())}
    if beam_name not in beams:
        raise ValueError(f'no bench beam {beam_name!r} for {gripper!r}')
    beam = beams[beam_name]
    w, x, y, z = beam.quat
    # The beam is the site's z axis; the plate lies across it.
    direction = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    centre = ' '.join(
        f'{p + OCCLUDER_DISTANCE_M * d:.6g}' for p, d in zip(beam.position, direction, strict=True)
    )
    size = ' '.join(f'{v:g}' for v in OCCLUDER_HALF_SIZE_M)
    quat = ' '.join(f'{v:.12g}' for v in beam.quat)
    # Its own (welded) body: a rangefinder ignores the body of its site, the world.
    return (
        f'<body name="bench_occluder_{beam_name}" pos="{centre}" quat="{quat}">'
        f'<geom name="bench_occluder_{beam_name}" type="box" size="{size}" '
        f'contype="0" conaffinity="0" rgba="0.1 0.1 0.1 1"/></body>'
    )


@dataclass(frozen=True)
class Measurement:
    """The model's output for one ray sample."""

    validity: str  # observation.Validity values: valid, no_return, out_of_range, dropout
    value: float  # m; NaN unless valid
    uncertainty: float  # m, 1 sigma; NaN unless valid


@dataclass(frozen=True)
class LaserModel:
    """``laser-displacement-model/1`` (see the module documentation)."""

    range_min_m: float = 0.050
    range_max_m: float = 0.150
    noise_sd_m: float = 0.00005
    resolution_m: float = 0.00001
    linearity_m: float = 0.0001
    dropout: float = 0.005
    rate_hz: float = RATE_HZ
    latency_s: float = 0.005
    version: str = SENSOR_MODEL_VERSION

    @property
    def uncertainty_m(self) -> float:
        """Return the reported one-sigma uncertainty."""
        return math.sqrt(
            self.noise_sd_m**2 + self.resolution_m**2 / 12.0 + self.linearity_m**2 / 3.0
        )

    def linearity_error(self, distance_m: float) -> float:
        """Return the systematic error at ``distance_m``: one smooth period over the span."""
        span = self.range_max_m - self.range_min_m
        return self.linearity_m * math.sin(2.0 * math.pi * (distance_m - self.range_min_m) / span)

    def measure(self, ray_m: float, rng: random.Random) -> Measurement:
        """Return the measurement of an ideal ray distance (negative or not finite: no hit)."""
        invalid = math.nan
        if not math.isfinite(ray_m) or ray_m < 0.0:
            return Measurement('no_return', invalid, invalid)
        if not self.range_min_m <= ray_m <= self.range_max_m:
            return Measurement('out_of_range', invalid, invalid)
        if rng.random() < self.dropout:
            return Measurement('dropout', invalid, invalid)
        noisy = ray_m + self.linearity_error(ray_m) + rng.gauss(0.0, self.noise_sd_m)
        value = round(noisy / self.resolution_m) * self.resolution_m
        return Measurement('valid', value, self.uncertainty_m)

    def to_record(self) -> dict[str, object]:
        """Return the model's declared parameters."""
        return asdict(self)


def seeded(seed: int, gripper: str, beam: str) -> random.Random:
    """Return the reproducible noise generator of one sensor in one run."""
    return random.Random(f'{seed}/{SENSOR_MODEL_VERSION}/{gripper}/{beam}')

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
Candidate combined-axis retention monitor (05D C07), not authorised.

``closing-axis-retention/0.1`` is a separately versioned candidate next to
``bench-laser-retention/1`` (criterion.py, unchanged). It serves the same
objective, criterion v2's (the object's centre within 5 mm of its
reference along all axes combined, and not lost), from the bench's
independent observations and task events only
(docs/architecture/closing-axis-observability-investigation.md, sections
2 and 5). It never sees evaluator data and is not fitted to v2's labels.

**Per sensor** (as criterion.py): a reference from the valid samples on the
support before the grasp (count, spread, range margin), then each valid
sample in the assessment interval (support removal to the end of the
trial) gives a displacement ``d = value - reference`` with
``sigma = hypot(u, u_ref)``. A sample stays usable for ``max_gap_s``
after it was taken (the coverage requirement), so that a dropout does not
open a hole.

**Per axis and time bin** (``bin_s``), an interval for the centre's
displacement, widened by ``guard`` sigma:

- *vertical*, from the bottom beam and its mirror (two points of the
  bottom face, ``a`` either side of the closing plane): ``[min, max]`` of
  the two. A rotation about the closing axis moves them oppositely and the
  centre lies between them (for a flat bottom up to about ``2a/d``
  radians; a symmetric curved bottom moves both alike), so the interval
  contains the centre where one surface alone would not;
- *free axis*, from the side beam: one surface, taken as the centre (as
  05B; a yaw of a box moves it by under 0.4 mm, a diagonal box 2.9 mm:
  a declared blind spot);
- *closing axis*, from the pair (``closing_low_pos`` looking towards
  ``-closing``, ``closing_low_neg`` towards ``+closing``): the midpoint
  ``m = (d_neg - d_pos) / 2`` widened by the apparent width change
  ``|s| = |d_neg + d_pos| / 2``, so curvature, sliding faces and rotations
  that move the two faces differently widen the bound instead of biasing
  it. **No pair, no closing-axis bound** (the Robotiq bench).

Then ``U`` (upper bound of the norm: each axis's largest magnitude) and
``L`` (lower bound: each axis's distance of its interval from zero) per
bin.

**Verdict**:

- ``failure`` if ``L > tolerance`` in ``persistence`` consecutive bins, or
  a 05B-type beam (bottom, mirror, side) left its measuring path for
  ``persistence`` consecutive samples (its reference margin makes that a
  displacement beyond the tolerance, as in criterion.py). A pair beam
  leaving its path is **not** failure evidence (the face may have risen
  above the plane by less than the tolerance): it leaves the closing axis
  unbounded;
- ``success`` only if every axis is bounded in every bin of the interval
  and ``U <= tolerance`` throughout, the closing axis included, and the
  supplementary joint evidence is consistent;
- ``unknown`` otherwise, with the reasons (``closing_axis_unobserved``,
  ``axis_unbounded:<axis>``, ``bound_above_tolerance``, reference and
  calibration problems, ``joint_inconsistent``).

**Joints** (optional, supplementary only): the aperture the application
observes. They can only turn a success into ``unknown``: if the aperture
closed by more than ``joint_closure_m`` after support removal (the fingers
closing on nothing) while the lasers report the object within tolerance.
They never confirm and never fail a trial.

**Rotation** is a diagnostic (``rotation``), never failure evidence: the
tilt about the closing axis from the bottom pair,
``atan((d_bottom - d_mirror) / (a_bottom - a_mirror))``, which assumes a
flat bottom face and is reported with that assumption. Since 0.2 (05D
C09) the observed tilt only **widens** the single-surface estimates
(vertical and free axis) by ``2 r sin(theta / 2)``, the largest movement
of a surface point relative to the centre for ``r <= rotation_lever_m``:
the first-order cancellation of the bottom pair does not hold at large
angles (a 70 mm cylinder tilted 30 degrees: centre 4.2 mm, bound 6.5 mm in
0.1). Widening can turn a success or a failure into ``unknown``, never
the reverse. Rotations the bench does not observe (about the free and
vertical axes) are not corrected: declared blind spots.

**Obstruction** (0.2): the two references of a symmetric pair (the closing
pair; the bottom beam and its mirror) must agree within
``reference_asymmetry_m``; otherwise ``reference_asymmetric:<beam>`` and no
success (an obstruction in one beam leaves the pair's bounds conservative,
so its failure evidence is kept).
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass, field
import hashlib
import json
import math

from grasping_control.experimental.outcome.criterion import (
    _LEFT_PATH,
    _max_gap,
    _reference,
    CriterionParameters,
    Outcome,
    SensorSpec,
    TaskEvents,
)
from grasping_control.experimental.outcome.observation import SensorObservation

MONITOR_VERSION = 'closing-axis-retention/0.2'
AXES = ('vertical', 'free', 'closing')


@dataclass(frozen=True)
class MonitorParameters:
    """The candidate's declared parameters (none fitted to evaluator labels)."""

    tolerance_m: float = 0.005  # the task tolerance (03B), as bench-laser-retention/1
    guard: float = 3.0
    persistence: int = 2
    max_gap_s: float = 0.1
    reference_min_samples: int = 5
    reference_max_sd_factor: float = 3.0
    bin_s: float = 0.01
    joint_closure_m: float = 0.005
    # The bench envelope: every accepted object fits a sphere of this radius
    # about its centre (development library: at most 46.1 mm, cylinder_d70).
    rotation_lever_m: float = 0.050
    # Largest difference between the two references of a symmetric pair that
    # placement allows (pair: 2 x 1 mm placement error; bottom pair: 20 mm x
    # tan 2 deg = 0.7 mm), with margin. A larger one is an obstruction.
    reference_asymmetry_m: float = 0.006
    version: str = MONITOR_VERSION

    def __post_init__(self) -> None:
        """Reject parameters the monitor cannot apply."""
        if not (self.tolerance_m > 0 and self.max_gap_s > 0 and self.bin_s > 0):
            raise ValueError('tolerance, max_gap and bin must be positive')
        if self.guard < 0 or self.persistence < 1 or self.joint_closure_m <= 0:
            raise ValueError('guard >= 0, persistence >= 1, joint_closure > 0 required')
        if self.rotation_lever_m < 0 or self.reference_asymmetry_m <= 0:
            raise ValueError('rotation_lever >= 0 and reference_asymmetry > 0 required')

    def reference_parameters(self) -> CriterionParameters:
        """Return the reference checks shared with bench-laser-retention/1."""
        return CriterionParameters(
            tolerance_m=self.tolerance_m,
            guard=self.guard,
            persistence=self.persistence,
            max_gap_s=self.max_gap_s,
            reference_min_samples=self.reference_min_samples,
            reference_max_sd_factor=self.reference_max_sd_factor,
        )

    def to_record(self) -> dict[str, object]:
        """Return the parameters as a JSON-compatible record."""
        return asdict(self)

    def digest(self) -> str:
        """Return the sha256 of the canonical parameter record."""
        text = json.dumps(self.to_record(), sort_keys=True, separators=(',', ':'))
        return hashlib.sha256(text.encode()).hexdigest()


@dataclass(frozen=True)
class BenchLayout:
    """
    Which sensor measures what, from the bench's calibration (no object data).

    ``bottom``: (bottom beam, mirror) and their free-axis offsets ``a``;
    ``side``: the free-axis beam; ``pair``: (beam towards -closing, beam
    towards +closing) or None where the bench has no closing-axis pair.
    """

    gripper: str
    specs: tuple[SensorSpec, ...]
    bottom: tuple[str, str]
    bottom_offsets_m: tuple[float, float]
    side: str
    pair: tuple[str, str] | None

    def required(self) -> tuple[str, ...]:
        """Return the sensors every verdict needs."""
        names = (*self.bottom, self.side, *(self.pair or ()))
        return tuple(names)

    def to_record(self) -> dict[str, object]:
        """Return the layout as a JSON-compatible record."""
        return {
            'gripper': self.gripper,
            'specs': [asdict(spec) for spec in self.specs],
            'bottom': list(self.bottom),
            'bottom_offsets_m': list(self.bottom_offsets_m),
            'side': self.side,
            'pair': list(self.pair) if self.pair else None,
        }


@dataclass(frozen=True)
class JointSample:
    """The aperture the application observed (supplementary evidence only)."""

    stamp: float
    aperture_m: float


@dataclass(frozen=True)
class SensorSummary:
    """One sensor's reference and coverage in the assessment interval."""

    sensor_id: str
    reasons: tuple[str, ...]
    reference_m: float | None = None
    reference_sigma_m: float | None = None
    samples: int = 0
    valid_samples: int = 0
    left_path_samples: int = 0
    max_gap_s: float | None = None
    max_abs_displacement_m: float | None = None


@dataclass(frozen=True)
class MonitorAssessment:
    """The candidate's result for a trial."""

    outcome: Outcome
    reasons: tuple[str, ...]
    sensors: tuple[SensorSummary, ...]
    bins: int = 0
    bounded_bins: dict[str, int] = field(default_factory=dict)
    max_axis_bound_m: dict[str, float | None] = field(default_factory=dict)
    max_upper_bound_m: float | None = None
    max_lower_bound_m: float | None = None
    rotation: dict[str, object] = field(default_factory=dict)
    joints: dict[str, object] = field(default_factory=dict)
    decided_at: float | None = None
    parameters: MonitorParameters = field(default_factory=MonitorParameters)

    def to_record(self) -> dict[str, object]:
        """Return the assessment as a JSON-compatible record (diagnostics apart)."""
        return {
            'monitor': self.parameters.version,
            'parameters_sha256': self.parameters.digest(),
            'outcome': self.outcome.value,
            'reasons': list(self.reasons),
            'decided_at': self.decided_at,
            'bins': self.bins,
            'bounded_bins': self.bounded_bins,
            'max_axis_bound_m': self.max_axis_bound_m,
            'max_upper_bound_m': self.max_upper_bound_m,
            'max_lower_bound_m': self.max_lower_bound_m,
            'sensors': [asdict(sensor) for sensor in self.sensors],
            'diagnostic_only': {'rotation': self.rotation, 'joints': self.joints},
        }


@dataclass
class _Track:
    """A sensor's displacements in the interval, in time order."""

    reference: float
    sigma: float
    samples: list[SensorObservation]


def assess(
    observations: Iterable[SensorObservation],
    events: TaskEvents,
    layout: BenchLayout,
    parameters: MonitorParameters | None = None,
    joints: Sequence[JointSample] | None = None,
) -> MonitorAssessment:
    """Apply the candidate monitor to a trial's observations and task events."""
    parameters = parameters or MonitorParameters()
    problems = events.problems()
    if problems:
        return MonitorAssessment(Outcome.UNKNOWN, tuple(problems), (), parameters=parameters)
    reasons: list[str]
    specs = {spec.sensor_id: spec for spec in layout.specs}
    missing_specs = [name for name in layout.required() if name not in specs]
    if missing_specs:
        undeclared = tuple(f'undeclared_sensor:{name}' for name in missing_specs)
        return MonitorAssessment(Outcome.UNKNOWN, undeclared, (), parameters=parameters)
    by_sensor: dict[str, list[SensorObservation]] = {name: [] for name in specs}
    unexpected: set[str] = set()
    for observation in observations:
        if observation.sensor_id in by_sensor:
            by_sensor[observation.sensor_id].append(observation)
        else:
            unexpected.add(observation.sensor_id)
    reasons = [f'unexpected_sensor:{name}' for name in sorted(unexpected)]
    tracks: dict[str, _Track] = {}
    summaries = []
    for name in layout.required():
        samples = sorted(by_sensor[name], key=lambda s: (s.stamp, s.sequence))
        summary, track = _sensor(specs[name], samples, events, parameters)
        summaries.append(summary)
        reasons.extend(f'{reason}:{name}' for reason in summary.reasons)
        if track is not None:
            tracks[name] = track
    for first, second in (layout.bottom, *((layout.pair,) if layout.pair else ())):
        if first in tracks and second in tracks:
            difference = abs(tracks[first].reference - tracks[second].reference)
            if difference > parameters.reference_asymmetry_m:
                reasons.append(f'reference_asymmetric:{first}')
    return _decide(layout, tracks, tuple(summaries), reasons, events, parameters, joints)


def _sensor(
    spec: SensorSpec,
    samples: list[SensorObservation],
    events: TaskEvents,
    parameters: MonitorParameters,
) -> tuple[SensorSummary, _Track | None]:
    if not samples:
        return SensorSummary(spec.sensor_id, ('missing',)), None
    if any(
        s.calibration_version != spec.calibration_version
        or s.quantity != spec.quantity
        or s.unit != spec.unit
        for s in samples
    ):
        return SensorSummary(spec.sensor_id, ('calibration_mismatch',)), None
    at_rest = [
        s for s in samples if events.reference_start <= s.stamp <= events.reference_end and s.valid
    ]
    reference = _reference(spec, at_rest, parameters.reference_parameters())
    if isinstance(reference, str):
        return SensorSummary(spec.sensor_id, (reference,)), None
    window = [s for s in samples if events.support_removed <= s.stamp <= events.trial_end]
    valid = [s for s in window if s.valid]
    gap = _max_gap([s.stamp for s in valid], events.support_removed, events.trial_end)
    summary = SensorSummary(
        spec.sensor_id,
        ('coverage_gap',) if gap > parameters.max_gap_s else (),
        reference_m=reference[0],
        reference_sigma_m=reference[1],
        samples=len(window),
        valid_samples=len(valid),
        left_path_samples=sum(1 for s in window if s.validity in _LEFT_PATH),
        max_gap_s=gap,
        max_abs_displacement_m=max((abs(s.value - reference[0]) for s in valid), default=None),
    )
    return summary, _Track(reference[0], reference[1], window)


@dataclass
class _Latest:
    """A sensor's latest usable displacement at a bin."""

    displacement: float
    sigma: float
    stamp: float


def _decide(
    layout: BenchLayout,
    tracks: Mapping[str, _Track],
    summaries: tuple[SensorSummary, ...],
    reasons: list[str],
    events: TaskEvents,
    parameters: MonitorParameters,
    joints: Sequence[JointSample] | None,
) -> MonitorAssessment:
    tolerance, guard = parameters.tolerance_m, parameters.guard
    first_bin = math.floor(events.support_removed / parameters.bin_s)
    last_bin = math.floor(events.trial_end / parameters.bin_s)
    latest: dict[str, _Latest | None] = dict.fromkeys(tracks)
    cursor = dict.fromkeys(tracks, 0)
    left_run = dict.fromkeys(tracks, 0)
    upper_max = lower_max = 0.0
    axis_max: dict[str, float] = dict.fromkeys(AXES, 0.0)
    bounded = dict.fromkeys(AXES, 0)
    all_bounded = True
    failure_run: list[float] = []
    failure_at: float | None = None
    rotation_max = 0.0
    rotation_bins = 0
    bins = 0
    for index in range(first_bin, last_bin + 1):
        end = (index + 1) * parameters.bin_s
        bins += 1
        left_exceeded = False
        for name, track in tracks.items():
            samples = track.samples
            while cursor[name] < len(samples) and samples[cursor[name]].stamp < end:
                sample = samples[cursor[name]]
                cursor[name] += 1
                if sample.valid:
                    latest[name] = _Latest(
                        sample.value - track.reference,
                        math.hypot(sample.uncertainty, track.sigma),
                        sample.stamp,
                    )
                    left_run[name] = 0
                elif sample.validity in _LEFT_PATH:
                    left_run[name] += 1
                    latest[name] = None
                    if left_run[name] >= parameters.persistence and _is_beam(layout, name):
                        left_exceeded = True
        usable = {
            name: value
            for name, value in latest.items()
            if value is not None and end - value.stamp <= parameters.max_gap_s
        }
        tilt = _tilt(layout, usable)
        intervals = _intervals(layout, usable, guard, _lever_error(tilt, parameters))
        if tilt is not None:
            rotation_bins += 1
            rotation_max = max(rotation_max, abs(tilt[0]))
        for axis in AXES:
            interval = intervals.get(axis)
            if interval is None:
                all_bounded = False
                continue
            bounded[axis] += 1
            axis_max[axis] = max(axis_max[axis], abs(interval[0]), abs(interval[1]))
        upper = math.sqrt(sum(max(abs(lo), abs(hi)) ** 2 for lo, hi in intervals.values()))
        lower = math.sqrt(sum(_distance(lo, hi) ** 2 for lo, hi in intervals.values()))
        if len(intervals) == len(AXES):
            upper_max = max(upper_max, upper)
        lower_max = max(lower_max, lower)
        if left_exceeded or lower > tolerance:
            failure_run.append(index * parameters.bin_s)
            if failure_at is None and (
                left_exceeded or len(failure_run) >= parameters.persistence
            ):
                failure_at = failure_run[0]
        elif intervals:
            failure_run = []
    joint_record = _joints(joints, events, parameters)
    rotation: dict[str, object] = {
        'quantity': 'tilt_about_closing_axis_deg',
        'assumption': 'flat bottom face at the two bottom beams',
        'max_abs_deg': math.degrees(rotation_max) if rotation_bins else None,
        'bins': rotation_bins,
    }

    def verdict(outcome: Outcome, decided_at: float | None) -> MonitorAssessment:
        return MonitorAssessment(
            outcome,
            tuple(reasons),
            summaries,
            bins=bins,
            bounded_bins=bounded,
            max_axis_bound_m={a: (axis_max[a] if bounded[a] else None) for a in AXES},
            max_upper_bound_m=upper_max if all_bounded else None,
            max_lower_bound_m=lower_max,
            rotation=rotation,
            joints=joint_record,
            decided_at=decided_at,
            parameters=parameters,
        )

    if failure_at is not None:
        reasons.append('lower_bound_above_tolerance')
        return verdict(Outcome.FAILURE, failure_at)
    if layout.pair is None:
        reasons.append('closing_axis_unobserved')
    reasons.extend(f'axis_unbounded:{a}' for a in AXES if bounded[a] < bins)
    if all_bounded and upper_max > tolerance:
        reasons.append('bound_above_tolerance')
    if joint_record.get('inconsistent'):
        reasons.append('joint_inconsistent')
    sensor_problems = any(summary.reasons for summary in summaries)
    if (
        all_bounded
        and upper_max <= tolerance
        and not sensor_problems
        and not joint_record.get('inconsistent')
        and not any(r.startswith(('unexpected_sensor', 'reference_asymmetric')) for r in reasons)
        and len(tracks) == len(layout.required())
    ):
        return verdict(Outcome.SUCCESS, events.trial_end)
    return verdict(Outcome.UNKNOWN, events.trial_end)


def _is_beam(layout: BenchLayout, name: str) -> bool:
    """Return whether leaving the path is failure evidence (05B-type beams, not the pair)."""
    return name in (*layout.bottom, layout.side)


def _distance(lo: float, hi: float) -> float:
    if lo <= 0.0 <= hi:
        return 0.0
    return min(abs(lo), abs(hi))


def _lever_error(tilt: tuple[float, float] | None, parameters: MonitorParameters) -> float:
    """
    Return how far the observed rotation can move a surface point relative to the centre.

    A point at distance ``r <= rotation_lever_m`` from the centre moves by
    ``2 r sin(theta / 2)`` relative to it under a rotation ``theta``; theta
    is the observed tilt plus its guard band. The rotation only widens the
    single-surface estimates (it is never failure evidence).
    """
    if tilt is None:
        return 0.0
    angle, sigma = tilt
    theta = min(abs(angle) + parameters.guard * sigma, math.pi)
    return 2.0 * parameters.rotation_lever_m * math.sin(theta / 2.0)


def _intervals(
    layout: BenchLayout, usable: Mapping[str, _Latest], guard: float, lever: float = 0.0
) -> dict[str, tuple[float, float]]:
    """Return the centre-displacement interval of every axis that is bounded now."""
    intervals: dict[str, tuple[float, float]] = {}
    first, second = layout.bottom
    if first in usable and second in usable:
        a, b = usable[first], usable[second]
        margin = guard * max(a.sigma, b.sigma) + lever
        intervals['vertical'] = (
            min(a.displacement, b.displacement) - margin,
            max(a.displacement, b.displacement) + margin,
        )
    if layout.side in usable:
        side = usable[layout.side]
        margin = guard * side.sigma + lever
        intervals['free'] = (-side.displacement - margin, -side.displacement + margin)
    if layout.pair is not None:
        towards_minus, towards_plus = layout.pair
        if towards_minus in usable and towards_plus in usable:
            pos, neg = usable[towards_minus], usable[towards_plus]
            middle = (neg.displacement - pos.displacement) / 2
            width = abs(neg.displacement + pos.displacement) / 2
            margin = guard * math.hypot(pos.sigma, neg.sigma)
            intervals['closing'] = (middle - width - margin, middle + width + margin)
    return intervals


def _tilt(layout: BenchLayout, usable: Mapping[str, _Latest]) -> tuple[float, float] | None:
    """Return the tilt about the closing axis and its sigma (rad) from the bottom pair."""
    first, second = layout.bottom
    if first not in usable or second not in usable:
        return None
    a_first, a_second = layout.bottom_offsets_m
    rise = usable[first].displacement - usable[second].displacement
    span = a_first - a_second
    sigma = math.hypot(usable[first].sigma, usable[second].sigma) / abs(span)
    return math.atan2(rise, span), sigma


def _joints(
    joints: Sequence[JointSample] | None, events: TaskEvents, parameters: MonitorParameters
) -> dict[str, object]:
    """Return the supplementary joint evidence: the aperture's change after support removal."""
    if joints is None:
        return {'used': False}
    before = [j.aperture_m for j in joints if j.stamp <= events.support_removed]
    after = [
        j.aperture_m
        for j in joints
        if events.support_removed <= j.stamp <= events.trial_end and math.isfinite(j.aperture_m)
    ]
    if not before or not after:
        return {'used': True, 'available': False, 'inconsistent': False}
    reference = before[-1]
    closure = reference - min(after)
    opening = max(after) - reference
    return {
        'used': True,
        'available': True,
        'reference_aperture_m': reference,
        'max_closure_m': closure,
        'max_opening_m': opening,
        'inconsistent': closure > parameters.joint_closure_m,
    }


def layout_from_records(gripper: str, records: Iterable[Mapping[str, object]]) -> BenchLayout:
    """Return the bench layout of ``gripper`` from sensor spec records (calibration)."""
    specs = tuple(
        SensorSpec(
            sensor_id=str(r['sensor_id']),
            calibration_version=str(r['calibration_version']),
            range_min_m=float(str(r['range_min_m'])),
            range_max_m=float(str(r['range_max_m'])),
        )
        for r in records
    )
    names = {spec.sensor_id.rsplit('/', 1)[-1]: spec.sensor_id for spec in specs}
    pair = None
    if 'closing_low_pos' in names and 'closing_low_neg' in names:
        pair = (names['closing_low_pos'], names['closing_low_neg'])
    free_axis_offsets = (0.010, -0.010)
    return BenchLayout(
        gripper=gripper,
        specs=specs,
        bottom=(names['laser_bottom'], names['laser_bottom_mirror']),
        bottom_offsets_m=free_axis_offsets,
        side=names['laser_side'],
        pair=pair,
    )

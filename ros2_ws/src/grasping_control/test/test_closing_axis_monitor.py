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

"""Tests of the candidate combined-axis retention monitor (05D C07)."""

from __future__ import annotations

from collections.abc import Callable
import math

from grasping_control.experimental.outcome import closing_axis
from grasping_control.experimental.outcome.closing_axis import (
    BenchLayout,
    JointSample,
    MonitorParameters,
)
from grasping_control.experimental.outcome.criterion import Outcome, SensorSpec, TaskEvents
from grasping_control.experimental.outcome.observation import SensorObservation, Validity
import pytest

U = 7.6e-5  # the sensor model's one-sigma uncertainty
EVENTS = TaskEvents(0.2, 0.5, 2.0, 2.5, 3.5, 4.0)
NAMES = ('laser_bottom', 'laser_side', 'closing_low_pos', 'closing_low_neg', 'laser_bottom_mirror')
REST = {
    'laser_bottom': 0.102,
    'laser_side': 0.075,
    'closing_low_pos': 0.095,
    'closing_low_neg': 0.095,
    'laser_bottom_mirror': 0.102,
}


def sid(gripper: str, name: str) -> str:
    """Return the sensor id."""
    return f'bench/{gripper}/{name}'


def layout(gripper: str = 'franka_hand', pair: bool = True) -> BenchLayout:
    """Build the candidate layout: Franka with its pair, Robotiq without."""
    names = NAMES if pair else tuple(n for n in NAMES if not n.startswith('closing'))
    records = [
        {
            'sensor_id': sid(gripper, n),
            'calibration_version': 'cal/1',
            'range_min_m': 0.05,
            'range_max_m': 0.15,
        }
        for n in names
    ]
    return closing_axis.layout_from_records(gripper, records)


Motion = Callable[[float], float | str]


def observations(
    motions: dict[str, Motion] | None = None,
    gripper: str = 'franka_hand',
    names: tuple[str, ...] = NAMES,
    end: float = 4.0,
    calibration: dict[str, str] | None = None,
) -> list[SensorObservation]:
    """Return 100 Hz observations: rest value plus a displacement, or a validity."""
    motions = motions or {}
    result = []
    for name in names:
        for step in range(round(end * 100) + 1):
            t = step / 100
            change = motions[name](t) if name in motions else 0.0
            if isinstance(change, str):
                value, uncertainty, validity = math.nan, math.nan, Validity(change)
            else:
                value, uncertainty, validity = REST[name] + change, U, Validity.VALID
            result.append(
                SensorObservation(
                    t,
                    sid(gripper, name),
                    step,
                    'distance',
                    'm',
                    value,
                    uncertainty,
                    validity,
                    (calibration or {}).get(name, 'cal/1'),
                    'simulated:laser-displacement-model/1',
                )
            )
    return result


def after(start: float, value: float | str) -> Motion:
    """Return a displacement of ``value`` from ``start`` on."""
    return lambda t: value if t >= start else 0.0


def test_steady_object_is_success() -> None:
    """Nothing moves: every axis bounded near zero."""
    result = closing_axis.assess(observations(), EVENTS, layout())
    assert result.outcome is Outcome.SUCCESS, result.reasons
    # 0.2: the tilt's own noise (3 sigma, about 0.9 deg) widens vertical and free by 0.8 mm
    assert result.max_upper_bound_m is not None and result.max_upper_bound_m < 0.002


def test_without_a_pair_the_closing_axis_is_unobserved() -> None:
    """The Robotiq bench has no pair: never a success, whatever the other axes say."""
    names = tuple(n for n in NAMES if not n.startswith('closing'))
    result = closing_axis.assess(
        observations(gripper='robotiq_2f85', names=names),
        EVENTS,
        layout('robotiq_2f85', pair=False),
    )
    assert result.outcome is Outcome.UNKNOWN
    assert 'closing_axis_unobserved' in result.reasons


def test_closing_axis_displacement_is_a_failure() -> None:
    """The 05C false-success mechanism: the object slides along the closing axis."""
    motions = {'closing_low_pos': after(2.6, -0.020), 'closing_low_neg': after(2.6, 0.020)}
    result = closing_axis.assess(observations(motions), EVENTS, layout())
    assert result.outcome is Outcome.FAILURE
    assert result.decided_at == pytest.approx(2.6, abs=0.011)


def test_axes_are_combined() -> None:
    """4 mm on each axis passes every per-axis check but not the norm."""
    motions = {
        'laser_bottom': after(2.6, -0.004),
        'laser_bottom_mirror': after(2.6, -0.004),
        'laser_side': after(2.6, -0.004),
        'closing_low_pos': after(2.6, -0.004),
        'closing_low_neg': after(2.6, 0.004),
    }
    result = closing_axis.assess(observations(motions), EVENTS, layout())
    assert result.outcome is Outcome.FAILURE
    small = {
        name: after(2.6, value / 2)
        for name, value in {
            'laser_bottom': -0.004,
            'laser_bottom_mirror': -0.004,
            'laser_side': -0.004,
            'closing_low_pos': -0.004,
            'closing_low_neg': 0.004,
        }.items()
    }
    assert closing_axis.assess(observations(small), EVENTS, layout()).outcome is Outcome.SUCCESS


def test_rotation_is_not_a_failure() -> None:
    """Opposite bottom readings (a tilt) bound the centre: unknown, never failure."""
    motions = {'laser_bottom': after(2.6, -0.008), 'laser_bottom_mirror': after(2.6, 0.006)}
    result = closing_axis.assess(observations(motions), EVENTS, layout())
    assert result.outcome is Outcome.UNKNOWN
    assert 'bound_above_tolerance' in result.reasons
    assert result.rotation['max_abs_deg'] == pytest.approx(
        math.degrees(math.atan2(0.014, 0.020)), abs=0.5
    )


def test_small_rotation_is_a_success_with_the_diagnostic() -> None:
    """A small tilt keeps the bound within tolerance; it is reported, not judged."""
    motions = {'laser_bottom': after(2.6, -0.0002), 'laser_bottom_mirror': after(2.6, 0.0002)}
    result = closing_axis.assess(observations(motions), EVENTS, layout())
    assert result.outcome is Outcome.SUCCESS, result.reasons
    assert result.rotation['max_abs_deg'] == pytest.approx(1.15, abs=0.05)
    assert 'rotation' in result.to_record()['diagnostic_only']  # type: ignore[operator]


def test_rotation_widens_the_single_surface_estimates() -> None:
    """A tilt of 11 degrees cannot be confirmed: surfaces move up to 2 r sin(theta/2)."""
    motions = {'laser_bottom': after(2.6, -0.002), 'laser_bottom_mirror': after(2.6, 0.002)}
    result = closing_axis.assess(observations(motions), EVENTS, layout())
    assert result.outcome is Outcome.UNKNOWN
    assert 'bound_above_tolerance' in result.reasons
    narrow = MonitorParameters(rotation_lever_m=0.0)
    assert closing_axis.assess(observations(motions), EVENTS, layout(), narrow).outcome is (
        Outcome.SUCCESS
    )


def test_large_rotation_is_not_a_failure() -> None:
    """
    05D C09: a 70 mm cylinder tilted 30 degrees, centre moved 4.2 mm.

    Both bottom points rose (+14.9, +3.7 mm) and the side face moved 6 mm:
    0.1 reported failure (lower bound 6.5 mm); the rotation now widens it.
    """
    motions = {
        'laser_bottom': after(2.6, 0.0149),
        'laser_bottom_mirror': after(2.6, 0.0037),
        'laser_side': after(2.6, 0.0060),
    }
    result = closing_axis.assess(observations(motions), EVENTS, layout())
    assert result.outcome is Outcome.UNKNOWN, result.reasons
    rigid = MonitorParameters(rotation_lever_m=0.0)
    assert closing_axis.assess(observations(motions), EVENTS, layout(), rigid).outcome is (
        Outcome.FAILURE
    )


def test_obstructed_beam_is_never_a_success() -> None:
    """A foreign surface in one beam of a symmetric pair: asymmetric references."""
    for name in ('closing_low_pos', 'laser_bottom_mirror'):
        motions = {name: after(0.0, -0.020)}
        result = closing_axis.assess(observations(motions), EVENTS, layout())
        assert result.outcome is Outcome.UNKNOWN
        first = 'laser_bottom' if 'bottom' in name else name
        assert f'reference_asymmetric:bench/franka_hand/{first}' in result.reasons


def test_apparent_width_change_widens_the_bound() -> None:
    """Both faces approaching their lasers is no translation but widens the interval."""
    motions = {'closing_low_pos': after(2.6, -0.003), 'closing_low_neg': after(2.6, -0.003)}
    assert closing_axis.assess(observations(motions), EVENTS, layout()).outcome is Outcome.SUCCESS
    motions['laser_bottom'] = after(2.6, -0.004)
    motions['laser_bottom_mirror'] = after(2.6, -0.004)
    result = closing_axis.assess(observations(motions), EVENTS, layout())
    assert result.outcome is Outcome.UNKNOWN


def test_pair_leaving_its_path_is_not_failure_evidence() -> None:
    """The face rising above the plane leaves the closing axis unbounded."""
    motions = {
        'closing_low_pos': after(2.6, 'no_return'),
        'closing_low_neg': after(2.6, 'no_return'),
    }
    result = closing_axis.assess(observations(motions), EVENTS, layout())
    assert result.outcome is Outcome.UNKNOWN
    assert 'axis_unbounded:closing' in result.reasons


def test_bottom_beam_leaving_its_path_is_a_failure() -> None:
    """A 05B-type beam losing the object is a loss, as in bench-laser-retention/1."""
    motions = {'laser_bottom': after(2.6, 'out_of_range')}
    assert closing_axis.assess(observations(motions), EVENTS, layout()).outcome is Outcome.FAILURE


def test_isolated_dropouts_are_bridged_but_gaps_are_not() -> None:
    """A dropout is covered by the previous sample; a 0.2 s outage is not."""
    single = {'closing_low_pos': lambda t: 'dropout' if abs(t - 3.0) < 0.005 else 0.0}
    assert closing_axis.assess(observations(single), EVENTS, layout()).outcome is Outcome.SUCCESS
    outage = {'closing_low_neg': lambda t: 'dropout' if 3.0 <= t < 3.2 else 0.0}
    result = closing_axis.assess(observations(outage), EVENTS, layout())
    assert result.outcome is Outcome.UNKNOWN
    assert 'coverage_gap:bench/franka_hand/closing_low_neg' in result.reasons


def test_missing_or_miscalibrated_pair_is_unknown() -> None:
    """No data or the wrong calibration for one pair beam: unknown."""
    names = tuple(n for n in NAMES if n != 'closing_low_neg')
    missing = closing_axis.assess(observations(names=names), EVENTS, layout())
    assert missing.outcome is Outcome.UNKNOWN
    assert 'missing:bench/franka_hand/closing_low_neg' in missing.reasons
    wrong = closing_axis.assess(
        observations(calibration={'closing_low_pos': 'cal/0'}), EVENTS, layout()
    )
    assert wrong.outcome is Outcome.UNKNOWN
    assert 'calibration_mismatch:bench/franka_hand/closing_low_pos' in wrong.reasons


def test_uncertain_observations_do_not_confirm() -> None:
    """Displacements within the guard band of the tolerance are not a success."""
    motions = {'closing_low_pos': after(2.6, -0.0049), 'closing_low_neg': after(2.6, 0.0049)}
    result = closing_axis.assess(observations(motions), EVENTS, layout())
    assert result.outcome is Outcome.UNKNOWN


def test_invalid_events_are_unknown() -> None:
    """Task events out of order frame no trial."""
    bad = TaskEvents(0.2, 0.5, 3.0, 2.5, 3.5, 4.0)
    assert closing_axis.assess(observations(), bad, layout()).outcome is Outcome.UNKNOWN


def test_joints_only_downgrade() -> None:
    """Fingers closing on nothing contradict a success; joints never upgrade."""
    steady = [JointSample(t / 100, 0.050) for t in range(401)]
    closed = [JointSample(t / 100, 0.050 if t < 260 else 0.030) for t in range(401)]
    assert (
        closing_axis.assess(observations(), EVENTS, layout(), joints=steady).outcome
        is Outcome.SUCCESS
    )
    inconsistent = closing_axis.assess(observations(), EVENTS, layout(), joints=closed)
    assert inconsistent.outcome is Outcome.UNKNOWN
    assert 'joint_inconsistent' in inconsistent.reasons
    names = tuple(n for n in NAMES if not n.startswith('closing'))
    robotiq = closing_axis.assess(
        observations(gripper='robotiq_2f85', names=names),
        EVENTS,
        layout('robotiq_2f85', pair=False),
        joints=steady,
    )
    assert robotiq.outcome is Outcome.UNKNOWN


def test_parameters_are_versioned() -> None:
    """The candidate is separately versioned from bench-laser-retention/1."""
    parameters = MonitorParameters()
    assert parameters.version == 'closing-axis-retention/0.2'
    assert len(parameters.digest()) == 64
    with pytest.raises(ValueError):
        MonitorParameters(persistence=0)


def test_layout_needs_declared_sensors() -> None:
    """A layout naming a sensor without a spec gives unknown."""
    base = layout()
    spec = SensorSpec('bench/franka_hand/other', 'cal/1', 0.05, 0.15)
    broken = BenchLayout(
        base.gripper, (spec,), base.bottom, base.bottom_offsets_m, base.side, base.pair
    )
    result = closing_axis.assess(observations(), EVENTS, broken)
    assert result.outcome is Outcome.UNKNOWN
    assert any(r.startswith('undeclared_sensor') for r in result.reasons)

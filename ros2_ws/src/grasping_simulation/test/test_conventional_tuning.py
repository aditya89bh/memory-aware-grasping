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
Conventional baseline tuning trials and the fixed selection rule (headless).

The trials measure retention with the evaluator's criterion (support
removed, downward load); the measurements are simulator ground truth and
serve only for offline tuning and reporting.
"""

from dataclasses import replace
from pathlib import Path

from grasping_simulation import conventional_tuning as tuning
from grasping_simulation.evaluation import EvaluatorLabel, RetentionCriteria
import pytest
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parent.parent
BENCHMARK = PACKAGE_ROOT.parents[2] / 'benchmarks' / 'conventional_baseline_tuning'
CRITERIA = RetentionCriteria()
FRANKA = tuning.TrialSettings(observation_window_s=1.0, settle_tolerance=5e-4, open_speed=0.1)
SEED_TRIAL = tuning.TuningTrial(
    'franka_hand', 'cylinder_d30', 'development', 0, 0.03, 0.0, 0.05, 20.0
)


def _run(trial: tuning.TuningTrial, directory: Path) -> tuning.TuningMeasurement:
    return tuning.run_trial(
        trial, FRANKA, CRITERIA, directory, PACKAGE_ROOT / 'mjcf', PACKAGE_ROOT / 'config'
    )


def test_a_firm_grasp_is_retained_under_the_load(tmp_path: Path) -> None:
    measured = _run(SEED_TRIAL, tmp_path)
    assert measured.label is EvaluatorLabel.RETAINED
    assert measured.displacement_under_load_m <= CRITERIA.max_displacement_m
    assert measured.first_contact_s is not None
    assert measured.effort_saturated  # resting on the object at the effort limit
    assert measured.contact_force_n > 0.0
    assert measured.final_position > 0.01  # stopped at the 30 mm object


def test_a_weak_grasp_drops_the_object(tmp_path: Path) -> None:
    measured = _run(replace(SEED_TRIAL, effort=5.0), tmp_path)
    assert measured.label is EvaluatorLabel.NOT_RETAINED
    assert measured.displacement_under_load_m > CRITERIA.max_displacement_m


def test_trials_are_deterministic(tmp_path: Path) -> None:
    trial = replace(SEED_TRIAL, offset_m=(0.001, -0.0015))
    assert _run(trial, tmp_path / 'a') == _run(trial, tmp_path / 'b')


def test_placement_offsets_are_reproducible_and_bounded() -> None:
    offsets = tuning.placement_offsets(7, 4, 0.002)
    assert offsets == tuning.placement_offsets(7, 4, 0.002)
    assert offsets[0] == (0.0, 0.0)
    assert len(offsets) == 4
    assert all(abs(v) <= 0.002 for offset in offsets for v in offset)
    with pytest.raises(ValueError):
        tuning.placement_offsets(7, 0, 0.002)


def test_settled_time_is_the_last_exit_from_the_band() -> None:
    samples = [(0.1, 0.0), (0.2, 0.5), (0.3, 0.98), (0.4, 1.02), (0.5, 1.0)]
    assert tuning.settled_time(samples, 1.0, 0.05) == 0.2
    assert tuning.settled_time(samples, 1.0, 0.01) == 0.4


def test_trial_values_are_checked() -> None:
    with pytest.raises(ValueError):
        replace(SEED_TRIAL, effort=0.0)
    with pytest.raises(ValueError):
        replace(SEED_TRIAL, speed=float('nan'))


def _record(
    speed: float, effort: float, label: str, name: str = 'a', duration: float = 1.0
) -> dict[str, object]:
    return {
        'gripper': 'g',
        'object_name': name,
        'speed': speed,
        'effort': effort,
        'label': label,
        'closing_duration_s': duration,
        'actuator_effort': effort,
        'contact_force_n': 1.0,
        'displacement_under_load_m': 0.0,
    }


R, N = EvaluatorLabel.RETAINED.value, EvaluatorLabel.NOT_RETAINED.value


def test_summaries_count_retention_and_repeatability() -> None:
    (summary,) = tuning.summarize(
        [_record(1.0, 1.0, R), _record(1.0, 1.0, N), _record(1.0, 1.0, R, 'b')]
    )
    assert (summary.trials, summary.retained) == (3, 2)
    assert not summary.repeatable  # object 'a' gave two labels


def test_summaries_are_per_gripper() -> None:
    other = {**_record(1.0, 1.0, R), 'gripper': 'h'}
    with pytest.raises(ValueError, match='per gripper'):
        tuning.summarize([_record(1.0, 1.0, R), other])


def test_selection_prefers_an_effort_margin_then_low_effort_then_short_duration() -> None:
    records = [
        _record(1.0, 1.0, N),
        _record(1.0, 2.0, R, duration=0.5),  # retained, but the next lower effort is not
        _record(1.0, 4.0, R, duration=0.9),
        _record(1.0, 8.0, R, duration=0.2),
        _record(2.0, 1.0, N),
        _record(2.0, 2.0, R, duration=0.4),
        _record(2.0, 4.0, R, duration=0.6),
        _record(2.0, 8.0, R, duration=0.1),
    ]
    chosen = tuning.select(tuning.summarize(records))
    assert (chosen.speed, chosen.effort) == (2.0, 4.0)


def test_selection_never_trades_retention_for_effort() -> None:
    records = [_record(1.0, 1.0, N), _record(1.0, 1.0, R, 'b'), _record(1.0, 9.0, R)]
    records.append(_record(1.0, 9.0, R, 'b'))
    assert tuning.select(tuning.summarize(records)).effort == 9.0


def test_the_benchmark_split_is_disjoint_and_declared() -> None:
    config = yaml.safe_load((BENCHMARK / 'config.yaml').read_text(encoding='utf-8'))
    development = set(config['split']['development'])
    held_out = set(config['split']['held_out'])
    assert development and held_out
    assert not development & held_out
    assert development | held_out <= set(config['categories'])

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
The targeted failure validation's declared design (05C).

Perturbations, the magnitude rule, the plan, the statistics, the
reconciliation of C08 and the separation of the bench monitor. Rows built
here are SYNTHETIC fixtures for the rules; they are not evidence.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
from types import ModuleType

import pytest

REPOSITORY = Path(__file__).resolve().parents[1]
SENSING = REPOSITORY / 'benchmarks' / 'outcome_sensing'


def _module(name: str, file: str) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, SENSING / file)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


targeted = _module('test_targeted_validation_harness', 'targeted_validation.py')
analysis = _module('test_targeted_validation_analysis', 'analyse_targeted.py')
reconcile = _module('test_targeted_validation_reconcile', 'reconcile_validation.py')


@pytest.mark.parametrize(
    ('gripper', 'free', 'closing'), [('franka_hand', 0, 1), ('robotiq_2f85', 1, 0)]
)
def test_perturbations_act_along_each_bench_axis(gripper: str, free: int, closing: int) -> None:
    perturbation = targeted.Perturbation
    assert perturbation('down', 20.0).load(gripper).force_n == (0.0, 0.0, -20.0)
    along_free = perturbation('free', 40.0).load(gripper)
    assert along_free.force_n[free] == 40.0 and along_free.force_n[closing] == 0.0
    along_closing = perturbation('closing', 40.0).load(gripper)
    assert along_closing.force_n[closing] == 40.0 and along_closing.force_n[free] == 0.0
    tilt = perturbation('tilt', 0.5).load(gripper)
    assert tilt.torque_nm[closing] == 0.5 and tilt.force_n == (0.0, 0.0, -5.0)
    yaw = perturbation('yaw', 1.0).load(gripper)
    assert yaw.torque_nm == (0.0, 0.0, 1.0) and yaw.name == 'yaw_1nm'
    assert perturbation('tilt', 0.25).name == 'tilt_0p25nm'
    assert not perturbation('down', 20.0).load(gripper).reference


def _row(gripper: str, family: str, magnitude: float, item: str, label: str) -> dict[str, object]:
    return {
        'gripper': gripper,
        'family': family,
        'magnitude': magnitude,
        'object_name': item,
        'classification': label,
    }


def test_the_magnitude_rule_takes_the_smallest_failing_candidate_and_the_one_below() -> None:
    rows = [
        _row('franka_hand', 'free', 20.0, 'a', 'excessive_displacement'),
        _row('franka_hand', 'free', 20.0, 'b', 'invalid_evaluation'),  # no reference
        _row('franka_hand', 'free', 40.0, 'a', 'lost_during_load'),
        _row('franka_hand', 'free', 40.0, 'b', 'lost_during_load'),
    ]
    chosen = {p.name for p in targeted.choose_perturbations(rows)['franka_hand']}
    assert {'free_20n', 'free_40n'} <= chosen
    # No candidate fails twice: the largest candidate, and the one below it.
    assert {'closing_20n', 'closing_40n', 'yaw_0p5nm', 'yaw_1nm'} <= chosen
    # The smallest candidate fails: no boundary magnitude below it.
    rows += [_row('franka_hand', 'down', 20.0, o, 'lost_during_load') for o in 'ab']
    down = [p for p in targeted.choose_perturbations(rows)['franka_hand'] if p.family == 'down']
    assert [p.name for p in down] == ['down_20n']


def test_the_declared_plan_from_the_recorded_pilot() -> None:
    targeted.PERTURBATIONS.update(targeted.declared_perturbations())
    trials = targeted.plan(['franka_hand', 'robotiq_2f85'])
    modes = [(t.case['mode'], t.case['case']) for t in trials]
    assert modes.count(('natural', 'grasp')) == 285
    assert modes.count(('natural', 'empty_closure')) == 6
    assert modes.count(('fault_occluder', 'grasp')) == 24
    assert len({t.scenario.scenario_id for t in trials}) == len(trials)
    # Development objects only, first repetition, nominal placement.
    development = {
        g: set(targeted.development_objects(g)) for g in ('franka_hand', 'robotiq_2f85')
    }
    for trial in trials:
        assert trial.scenario.split == 'development'
        assert trial.scenario.repetition == 0
        assert trial.scenario.object_name in development[trial.scenario.gripper]
    assert all(t.occluder for t in trials if t.case['mode'] == 'fault_occluder')


def test_exact_binomial_intervals() -> None:
    low, high = analysis.clopper_pearson(0, 60)
    assert low == 0.0 and high == pytest.approx(0.0596, abs=1e-4)
    low, high = analysis.clopper_pearson(5, 10)
    assert low == pytest.approx(0.1871, abs=1e-4) and high == pytest.approx(0.8129, abs=1e-4)
    assert analysis.clopper_pearson(0, 0) is None
    assert analysis.rate(3, 4)['rate'] == 0.75


def test_c08_reconciles_to_seven_valid_failures() -> None:
    result = reconcile.reconcile(REPOSITORY / 'results' / 'outcome_sensing' / 'validation')
    total = result['total']
    assert (total['trials'], total['grasp_trials'], total['empty_closures']) == (124, 120, 4)
    assert total['valid_reference_failures'] == 7
    assert total['valid_reference_successes'] == 109
    assert total['invalid_evaluations'] == 4
    assert (total['FP_false_success'], total['FN_false_failure']) == (0, 0)
    assert result['groups']['criterion_validation']['bench_failure_verdicts_on_grasp_trials'] == 9


def test_the_bench_monitor_subscribes_only_bench_sensors() -> None:
    import rclpy

    rclpy.init()
    try:
        for gripper in ('franka_hand', 'robotiq_2f85'):
            monitor = targeted.validate.BenchMonitor(gripper)
            try:
                # /clock: the node runs on simulation time (use_sim_time).
                topics = {s.topic_name for s in monitor.node.subscriptions} - {'/clock'}
                assert topics == {
                    f'/experimental_sensing/{beam.name}'
                    for beam in targeted.retention_sensors.BEAMS[gripper]
                }
            finally:
                monitor.close()
    finally:
        rclpy.shutdown()

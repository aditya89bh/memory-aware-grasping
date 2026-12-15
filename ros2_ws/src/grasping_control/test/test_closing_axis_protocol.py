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
Regression of the 05D closing-axis work (C11).

The declared protocol still matches the code it freezes; the checks and
the protocol use development objects only and their own seeds; recorded
check results are reproduced by the current monitor; the candidate
sensing stays opt-in.
"""

from __future__ import annotations

import importlib
import json
from pathlib import Path
import sys
import tempfile

from grasping_simulation import closing_axis_sensors, scenes
import pytest

REPOSITORY = Path(__file__).resolve().parents[4]
CLOSING = REPOSITORY / 'benchmarks' / 'closing_axis'
RESULTS = REPOSITORY / 'results' / 'closing_axis'
sys.path.insert(0, str(CLOSING))

checks = importlib.import_module('checks')
protocol = importlib.import_module('protocol')


def test_declared_protocol_matches_the_code() -> None:
    """A changed monitor, sensor, criterion, gate or source needs a new protocol version."""
    stored = json.loads(
        (RESULTS / 'protocol' / 'closing-axis-validation-1.json').read_text(encoding='utf-8')
    )
    assert stored == json.loads(json.dumps(protocol.declaration()))
    assert stored['status'].startswith('declared, not run')


def test_protocol_uses_development_objects_and_its_own_seeds() -> None:
    """No reserved object; seeds distinct from 05C and the 05D checks."""
    allowed = checks.development_objects()
    rows = protocol.trials()
    assert {row['object'] for row in rows} <= set(allowed)
    seeds = {protocol.PILOT_SEED, protocol.EFFORT_SEED, protocol.SENSING_SEED}
    assert not seeds & {6001, 6002, 6003}
    check_range = range(checks.SEED_BASE['observability'], checks.SEED_BASE['faults'] + 1000)
    assert not any(seed in check_range for seed in seeds)
    natural = [row for row in rows if row['kind'] == 'natural']
    assert all('occluder' not in row for row in natural)
    assert len({row['trial_id'] for row in rows}) == len(rows)


def test_checks_use_development_objects_only() -> None:
    """The C08 and C09 cases never name a reserved object."""
    allowed = set(checks.development_objects())
    declared = checks.observability_cases() + checks.fault_cases()
    assert {case.object_name for case in declared} <= allowed


@pytest.mark.parametrize(
    'case_id',
    [
        'observability/franka_hand/box_s050_h050_m0080_f050/closing_+50n',
        'observability/franka_hand/box_s050_h050_m0080_f050/none',
        'observability/robotiq_2f85/box_s050_h050_m0080_f050/none',
        'faults/franka_hand/cylinder_d70/tilt_0p3nm',
    ],
)
def test_recorded_checks_are_reproduced(case_id: str) -> None:
    """The current monitor reproduces the recorded 0.2 rows (headless, seeded)."""
    suite = case_id.split('/', 1)[0]
    path = RESULTS / 'checks' / 'monitor_0p2' / f'{suite}.jsonl'
    rows = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
    recorded = next(row for row in rows if row['case']['case_id'] == case_id)
    declared = checks.observability_cases() if suite == 'observability' else checks.fault_cases()
    case = next(c for c in declared if c.case_id == case_id)
    with tempfile.TemporaryDirectory() as directory:
        row = checks.run_case(case, Path(directory), recorded['seed'])
    assert json.loads(json.dumps(row['candidate'])) == recorded['candidate']
    assert row['reference_v2']['classification'] == recorded['reference_v2']['classification']


def test_candidate_sensing_is_opt_in() -> None:
    """Without the flag no candidate beam is in the scene."""
    with tempfile.TemporaryDirectory() as directory:
        path = scenes.write_scene(
            'franka_hand',
            'box_s050_h050_m0080_f050',
            Path(directory),
            None,
            'force_pid',
            bench_sensors=True,
        )
        text = path.read_text(encoding='utf-8')
    for beam in closing_axis_sensors.BEAMS['franka_hand']:
        assert beam.site() not in text

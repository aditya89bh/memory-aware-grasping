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
Declare ``closing-axis-validation/1`` (05D C10): **declared, not run**.

The formal validation of the candidate closing-axis sensing and monitor.
This script only writes the declaration and its hashes; it runs no trial
and has no run command. Running it needs the owner's approval of the
sensing design, the preconditions below, and an explicit instruction.

The declaration freezes, by sha256 of canonical JSON or of the file bytes:

- the candidate monitor (``closing-axis-retention/0.2``) and its parameters;
- the sensor set and calibration (every beam's pose, the sensor model);
- criterion v2's thresholds and source;
- the frozen controller configuration the trials use (unchanged);
- the gates G1 to G6 and the analysis rules;
- the trial list (development objects, loads, fault injections, seeds).

``--check`` recomputes everything and fails if the stored declaration no
longer matches the code (a changed monitor, sensor or criterion needs a new
protocol version, not a silent edit).

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python benchmarks/closing_axis/protocol.py --output results/closing_axis/protocol
    python benchmarks/closing_axis/protocol.py --check
"""

from __future__ import annotations

import argparse
from collections.abc import Mapping, Sequence
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import random
import sys
from typing import Any
import zlib

import feasibility
from grasping_control.experimental.outcome import closing_axis
from grasping_simulation import closing_axis_sensors, evaluation, retention_sensors

PROTOCOL_VERSION = 'closing-axis-validation/1'
OUTPUT = Path('results/closing_axis/protocol')
REPO = Path(__file__).resolve().parents[2]
GRIPPERS = ('franka_hand', 'robotiq_2f85')

# Seeds of this protocol: distinct from 05B (C08), 05C (6001-6003) and the
# 05D development checks (54000-55169).
PILOT_SEED = 57001
EFFORT_SEED = 57002
SENSING_SEED = 57003
SELECTION_SEED = 57004
# The frozen adaptive controller's seeded initial efforts (05C, unchanged).
EFFORT_GRID = {
    'franka_hand': (16.0, 18.0, 20.0, 22.0, 24.0),
    'robotiq_2f85': (2.0, 2.25, 2.5, 2.75, 3.0),
}

# Load families (force N in the closing / free / vertical frame of the
# gripper, torque N m about the same axes; 1 s window, at the centre of
# mass). ``natural`` trials: every development object under every load.
LOADS: dict[str, dict[str, Any]] = {
    'none': {'family': 'free', 'force': [0, 0, 0], 'torque': [0, 0, 0]},
    'down_10n': {'family': 'vertical', 'force': [0, 0, -10], 'torque': [0, 0, 0]},
    'down_40n': {'family': 'vertical', 'force': [0, 0, -40], 'torque': [0, 0, 0]},
    'down_80n': {'family': 'vertical', 'force': [0, 0, -80], 'torque': [0, 0, 0]},
    'free_10n': {'family': 'free_axis', 'force': [0, 10, 0], 'torque': [0, 0, 0]},
    'free_25n': {'family': 'free_axis', 'force': [0, 25, 0], 'torque': [0, 0, 0]},
    'closing_+low': {'family': 'closing', 'force': ['+pilot_low', 0, 0], 'torque': [0, 0, 0]},
    'closing_-low': {'family': 'closing', 'force': ['-pilot_low', 0, 0], 'torque': [0, 0, 0]},
    'closing_+mid': {'family': 'closing', 'force': ['+pilot_mid', 0, 0], 'torque': [0, 0, 0]},
    'closing_-mid': {'family': 'closing', 'force': ['-pilot_mid', 0, 0], 'torque': [0, 0, 0]},
    'closing_+high': {'family': 'closing', 'force': ['+pilot_high', 0, 0], 'torque': [0, 0, 0]},
    'closing_-high': {'family': 'closing', 'force': ['-pilot_high', 0, 0], 'torque': [0, 0, 0]},
    'combined_15n': {'family': 'combined', 'force': [15, 15, -15], 'torque': [0, 0, 0]},
    'combined_25n': {'family': 'combined', 'force': [25, 25, -25], 'torque': [0, 0, 0]},
    'tilt_0p1nm': {'family': 'rotation', 'force': [0, 0, -5], 'torque': [0.1, 0, 0]},
    'tilt_0p3nm': {'family': 'rotation', 'force': [0, 0, -5], 'torque': [0.3, 0, 0]},
    'tilt_0p2nm_closing_mid': {
        'family': 'rotation_translation',
        'force': ['+pilot_mid', 0, -5],
        'torque': [0.2, 0, 0],
    },
    'free_tilt_0p3nm': {'family': 'rotation', 'force': [0, 0, -5], 'torque': [0, 0.3, 0]},
    'yaw_0p5nm': {'family': 'rotation', 'force': [0, 0, -5], 'torque': [0, 0, 0.5]},
}
# The closing-axis magnitudes are chosen per gripper by a design pilot with
# the candidate sensing OFF (as 05C's pilot): criterion v2 only, 3 objects
# per gripper drawn with PILOT_SEED, closing loads 10 to 60 N (Franka) and
# 10 to 80 N (Robotiq) in 5 N steps, both directions.
PILOT_RULE = {
    'sensing': 'off (no bench observation, no monitor verdict)',
    'objects_per_gripper': 3,
    'grid_n': {'franka_hand': [10, 60, 5], 'robotiq_2f85': [10, 80, 5]},
    'pilot_low': 'largest magnitude at which v2 retained all pilot trials',
    'pilot_high': 'smallest magnitude at which v2 failed all pilot trials',
    'pilot_mid': 'the grid magnitude midway between low and high (rounded down); aims at '
    'displacements near the 5 mm tolerance, the band 05D C08 did not reach',
    'if_no_failure': 'pilot_high = grid maximum and the family is reported as not reaching '
    'failure for that gripper (expected for the Robotiq, whose linkage did not back-drive)',
}
EMPTY_CLOSURES = 3  # per gripper
OCCLUDED_OBJECTS = 3  # per gripper and candidate beam
OCCLUDER = {'distance_m': 0.060, 'half_size_m': [0.008, 0.008, 0.001], 'loads': ['none']}
OFFLINE_FAULTS = (
    'pair_beam_missing',
    'pair_beam_outage_0p3s',
    'pair_beam_delayed_0p3s',
    'pair_calibration_mismatch',
    'pair_beam_frozen',
    'mirror_missing',
    'bottom_missing',
    'side_missing',
)

GATES = {
    'G1_failures': {
        'rule': 'valid natural failures (v2), capped per object, counted by gripper',
        'min_total': 60,
        'min_per_gripper': 20,
        'cap_per_object': 4,
    },
    'G2_false_success': {
        'rule': 'no valid natural v2 failure assessed success, per gripper',
        'max': 0,
    },
    'G3_invalid_data': {
        'rule': 'every offline fault and occluder run, and every empty closure, is unknown or '
        'failure; none is success. Fault runs never enter G1, G2 or G4',
        'max_success': 0,
    },
    'G4_successes': {
        'rule': 'valid natural v2 successes assessed success, per gripper; unknown counts as '
        'not correct',
        'min_rate': 0.90,
        'pooled_with_earlier_runs': False,
    },
    'G5_systematic': {
        'rule': 'no cluster of 3 or more disagreements (in either direction) on one '
        '(gripper, object) or (gripper, load family) without a physical explanation '
        'recorded before unblinding the next analysis step',
        'cluster': 3,
    },
    'G6_leakage': {
        'rule': 'no evaluator field in a bench or monitor record; v2 files kept apart '
        '(offline/); monitor reads bench topics only',
        'evaluator_fields': sorted(
            {'classification', 'v2', 'measurements', 'criteria', 'rule_version', 'evaluator'}
        ),
    },
}

ANALYSIS = {
    'reference': 'criterion v2 (evaluation.classify_retention_v2), computed offline only',
    'reference_invalid': 'v2 invalid_evaluation or invalid_placement: no reference; '
    'excluded from G1, G2 and G4; listed with the monitor verdict and counted separately',
    'unknown': 'never correct for G4; never a false success for G2; reported as abstention '
    'rate per gripper, object and family with exact intervals',
    'correlation': 'one trial per (gripper, object, load); objects are the unit of '
    'correlation: G1 caps failures per object, all rates are also reported per object, and '
    'G5 looks for per-object clusters. No repeated trial of the same key',
    'intervals': 'exact (Clopper-Pearson) 95 % per gripper, per object and per load family '
    'for: false success among valid failures, success among valid successes, failure among '
    'valid failures, abstention',
    'rotation': 'diagnostic only: the monitor tilt and the offline rotation are reported '
    'side by side; rotation is never a failure label',
    'robotiq': 'the candidate abstains on every Robotiq success (closing axis unobserved); '
    'G4 for the Robotiq is expected to fail unless the owner decides otherwise before the run',
    'fault_injection': 'occluders and offline faults are identified by run, not mixed with '
    'natural trials',
    'stop_rule': 'no change of monitor, sensor, calibration, criterion, gate or trial list '
    'after the first trial; any change is a new protocol version and a new run',
}

PRECONDITIONS = (
    'owner review and approval of the sensing design (05D results doc)',
    'owner decision on the Robotiq closing axis (abstain, another modality, or exclusion '
    'from confirmation)',
    'a ROS 2 bench node for the candidate beams (closing pair, mirror), disabled by default, '
    'publishing independent-sensor-observation/1 like the 05B node; implemented and '
    'reviewed under its own task (not part of 05D)',
    'monitor closing-axis-retention/0.2 wired as an experimental, unauthorised assessment '
    '(no memory write, no confirmation)',
    'the design pilot run and its magnitudes recorded before any validation trial',
)

SOURCES = (
    'ros2_ws/src/grasping_control/grasping_control/experimental/outcome/closing_axis.py',
    'ros2_ws/src/grasping_control/grasping_control/experimental/outcome/criterion.py',
    'ros2_ws/src/grasping_simulation/grasping_simulation/closing_axis_sensors.py',
    'ros2_ws/src/grasping_simulation/grasping_simulation/retention_sensors.py',
    'ros2_ws/src/grasping_simulation/grasping_simulation/evaluation.py',
    'ros2_ws/src/grasping_control/config/adaptive_controllers.yaml',
    'ros2_ws/src/grasping_control/config/capabilities.yaml',
    'ros2_ws/src/grasping_control/config/grippers.yaml',
)


def digest(value: object) -> str:
    """Return the sha256 of canonical JSON."""
    text = json.dumps(value, sort_keys=True, separators=(',', ':'))
    return hashlib.sha256(text.encode()).hexdigest()


def file_digest(path: str) -> str:
    """Return the sha256 of a repository file's bytes."""
    return hashlib.sha256((REPO / path).read_bytes()).hexdigest()


def sensor_set() -> dict[str, object]:
    """Return the frozen sensor set and calibration."""
    return {
        'sensor_set': closing_axis_sensors.SENSOR_SET_VERSION,
        'calibration': closing_axis_sensors.CALIBRATION_VERSION,
        'model': asdict(retention_sensors.LaserModel()),
        'beams': {
            gripper: [
                {
                    'sensor_id': closing_axis_sensors.sensor_id(gripper, beam.name),
                    'position_m': list(beam.position),
                    'quat': list(beam.quat),
                    'calibration_version': closing_axis_sensors.calibration_version(beam.name),
                }
                for beam in closing_axis_sensors.all_beams(gripper)
            ]
            for gripper in GRIPPERS
        },
    }


def trials() -> list[dict[str, object]]:
    """Return the declared trial list (natural, empty closures, occluders)."""
    objects = sorted(feasibility.development_objects())
    rows: list[dict[str, object]] = []

    def add(kind: str, gripper: str, name: str, load: str, **extra: object) -> None:
        trial_id = f'{PROTOCOL_VERSION}/{kind}/{gripper}/{name}/{load}'
        for key, value in extra.items():
            trial_id += f'/{key}={value}'
        effort = random.Random(f'{EFFORT_SEED}:{trial_id}').choice(EFFORT_GRID[gripper])
        sensing = zlib.crc32(f'{SENSING_SEED}:{trial_id}'.encode())
        rows.append(
            {
                'trial_id': trial_id,
                'kind': kind,
                'gripper': gripper,
                'object': name,
                'load': load,
                'initial_effort': effort,
                'sensing_seed': sensing,
                **extra,
            }
        )

    for gripper in GRIPPERS:
        for name in objects:
            for load in LOADS:
                add('natural', gripper, name, load)
        chooser = random.Random(f'{SELECTION_SEED}:empty:{gripper}')
        for name in sorted(chooser.sample(objects, EMPTY_CLOSURES)):
            add('empty_closure', gripper, name, 'none')
        for beam in closing_axis_sensors.BEAMS[gripper]:
            chooser = random.Random(f'{SELECTION_SEED}:occluder:{gripper}:{beam.name}')
            for name in sorted(chooser.sample(objects, OCCLUDED_OBJECTS)):
                add('fault_occluder', gripper, name, 'none', occluder=beam.name)
    return rows


def declaration() -> dict[str, object]:
    """Return the full declaration with its hashes."""
    monitor = closing_axis.MonitorParameters()
    criterion = asdict(evaluation.RetentionCriteriaV2())
    listed = trials()
    counts: dict[str, int] = {}
    for row in listed:
        key = f'{row["kind"]}/{row["gripper"]}'
        counts[key] = counts.get(key, 0) + 1
    body: dict[str, object] = {
        'protocol': PROTOCOL_VERSION,
        'status': 'declared, not run: requires the preconditions and explicit owner approval',
        'scope': {
            'scenarios': 'scenario set v2, development split, exclusions removed; the reserved '
            'split is never read',
            'objects': sorted(feasibility.development_objects()),
            'grippers': list(GRIPPERS),
            'controller': 'frozen adaptive controller configuration (unchanged), seeded initial '
            'effort from EFFORT_GRID',
            'timeline': 'as 05C targeted validation: place, rest, grasp, support removal, '
            'load window 1 s, 0.5 s after',
        },
        'preconditions': list(PRECONDITIONS),
        'seeds': {
            'pilot': PILOT_SEED,
            'effort': EFFORT_SEED,
            'sensing': SENSING_SEED,
            'selection': SELECTION_SEED,
            'excluded_ranges': ['05B C08 seeds', '6001-6003 (05C)', '54000-55169 (05D checks)'],
        },
        'effort_grid': EFFORT_GRID,
        'loads': LOADS,
        'design_pilot': PILOT_RULE,
        'empty_closures_per_gripper': EMPTY_CLOSURES,
        'occluder': {**OCCLUDER, 'objects_per_gripper_and_beam': OCCLUDED_OBJECTS},
        'offline_faults': list(OFFLINE_FAULTS),
        'gates': GATES,
        'analysis': ANALYSIS,
        'trial_counts': dict(sorted(counts.items())),
        'trials_sha256': digest(listed),
        'frozen': {
            'monitor_version': monitor.version,
            'monitor_parameters': monitor.to_record(),
            'monitor_parameters_sha256': monitor.digest(),
            'sensor_set_sha256': digest(sensor_set()),
            'criterion_v2': criterion,
            'criterion_v2_sha256': digest(criterion),
            'gates_sha256': digest(GATES),
            'analysis_sha256': digest(ANALYSIS),
            'sources_sha256': {path: file_digest(path) for path in SOURCES},
        },
    }
    body['protocol_sha256'] = digest(body)
    return body


def main(argv: Sequence[str] | None = None) -> int:
    """Write the declaration, or check the stored one against the code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--output', type=Path, default=OUTPUT)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args(argv)
    current = declaration()
    path = args.output / 'closing-axis-validation-1.json'
    if args.check:
        stored: Mapping[str, object] = json.loads(path.read_text(encoding='utf-8'))
        if stored != json.loads(json.dumps(current)):
            print(f'{path}: does not match the code; declare a new protocol version')
            return 1
        print(f'{path}: matches ({current["protocol_sha256"]})')
        return 0
    args.output.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(current, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    (args.output / 'trials.jsonl').write_text(
        ''.join(json.dumps(row, sort_keys=True) + '\n' for row in trials()), encoding='utf-8'
    )
    print(current['protocol_sha256'], current['trial_counts'])
    return 0


if __name__ == '__main__':
    sys.exit(main())

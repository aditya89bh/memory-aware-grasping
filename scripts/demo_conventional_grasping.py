#!/usr/bin/env python3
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
Demonstrate the conventional grasping application on both simulated grippers.

Runs ``conventional_grasp.launch.py`` (the force_pid simulation, the gateway
and the ``conventional_grasp`` node) once per scenario, each in its own ROS 2
domain, and writes the application's trial records and a summary table to
the output directory:

    python scripts/demo_conventional_grasping.py --output /tmp/conventional_demo

Needs ROS 2 and the workspace sourced and the dev virtualenv active. The
summary reports what the *application* recorded: its commands, their
execution statuses, its own aperture reading and its own outcome
classification. Command completion is not a successful grasp, and an
application outcome is not an evaluator label: independent retention under
load is measured separately (benchmarks/conventional_baseline_tuning).
Nothing binary is written.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import subprocess
import sys

DOMAIN_BASE = 120  # ROS 2 domains DOMAIN_BASE + n, one per scenario


@dataclass(frozen=True)
class Scenario:
    """One demo run: a simulated object (simulator side) and a declared category."""

    name: str
    gripper: str
    simulated_object: str  # placed by the simulation; the application never reads it
    declared_category: str  # what the task declares to the application ('' none)


SCENARIOS = (
    Scenario('franka-cylinder', 'franka_hand', 'cylinder_d50', 'medium'),
    Scenario('robotiq-cylinder', 'robotiq_2f85', 'cylinder_d50', 'medium'),
    Scenario('franka-empty', 'franka_hand', '', 'small'),
    Scenario('robotiq-empty', 'robotiq_2f85', '', 'small'),
)


def run_scenario(scenario: Scenario, index: int, output: Path, timeout_s: float) -> Path:
    """Run ``scenario`` through ROS 2; return its record file."""
    record = output / f'{scenario.name}.jsonl'
    record.unlink(missing_ok=True)
    command = [
        'ros2',
        'launch',
        'grasping_control',
        'conventional_grasp.launch.py',
        f'system:={scenario.gripper}',
        f'object_category:={scenario.declared_category}',
        'release_after:=true',
        f'trial_prefix:={scenario.name}',
        f'record_file:={record}',
    ]
    if scenario.simulated_object:  # ros2 launch refuses an empty argument
        command.append(f'object:={scenario.simulated_object}')
    environment = {**os.environ, 'ROS_DOMAIN_ID': str(DOMAIN_BASE + index)}
    log = output / f'{scenario.name}.log'
    with log.open('w', encoding='utf-8') as stream:
        subprocess.run(
            command, env=environment, stdout=stream, stderr=subprocess.STDOUT, timeout=timeout_s
        )
    return record


def summary_row(scenario: Scenario, records: list[dict[str, object]]) -> list[str]:
    """Return one summary table row from a scenario's application records."""
    if not records:
        return [
            scenario.name,
            scenario.gripper,
            scenario.simulated_object or 'none',
            '-',
            '-',
            '-',
            'no record (see the log)',
            '',
        ]
    trial = records[0]
    commands = trial['commands']
    assert isinstance(commands, list)
    statuses = ', '.join(f'{c["operation"]} {c["result"]["status"]}' for c in commands)
    grasp = next((c for c in commands if c['operation'] == 'grasp'), None)
    aperture = '-'
    if grasp is not None:
        reading = grasp['result']['final_observation']['observation']['readings']['aperture']
        aperture = f'{reading["value"] * 1000:.1f} mm ({reading["status"]})'
    outcome = trial['outcome']
    assert isinstance(outcome, dict)
    return [
        scenario.name,
        scenario.gripper,
        scenario.simulated_object or 'none',
        scenario.declared_category or 'undeclared',
        statuses,
        aperture,
        str(outcome['label']),
        str(outcome['reason']),
    ]


HEADER = [
    'Scenario',
    'Gripper',
    'Simulated object',
    'Declared category',
    'Commands',
    'Grasp aperture (application reading)',
    'Application outcome',
    'Reason',
]
NOTES = """
- The simulated object is set up by the demo; the application only receives
  the declared category.
- Command statuses are execution results: a completed (or stalled) grasp is
  not a successful grasp.
- The application outcome is the application's own classification from its
  own evidence. It is UNKNOWN unless that evidence decides: the Franka's
  measured aperture closing to the stop is a FAILURE (nothing between the
  fingers); the Robotiq's aperture is an estimate, so its empty closure stays
  UNKNOWN. Nothing here is an evaluator label.
- Independent retention under load (evaluator): see
  results/conventional_baseline_tuning/ (headless replica).
"""


def summary(scenarios: list[tuple[Scenario, list[dict[str, object]]]]) -> str:
    """Return the summary as a Markdown table with its notes."""
    lines = ['| ' + ' | '.join(HEADER) + ' |', '|' + '---|' * len(HEADER)]
    for scenario, records in scenarios:
        lines.append('| ' + ' | '.join(summary_row(scenario, records)) + ' |')
    return '\n'.join(lines) + '\n' + NOTES


def main(argv: list[str] | None = None) -> int:
    """Run the scenarios and write the summary; return 1 if a scenario left no record."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument(
        '--scenario', action='append', choices=[s.name for s in SCENARIOS], help='repeatable'
    )
    parser.add_argument('--timeout', type=float, default=180.0, help='s per scenario')
    arguments = parser.parse_args(argv)
    arguments.output.mkdir(parents=True, exist_ok=True)
    chosen = [s for s in SCENARIOS if not arguments.scenario or s.name in arguments.scenario]
    results = []
    for index, scenario in enumerate(chosen):
        print(f'running {scenario.name} ...', flush=True)
        record = run_scenario(scenario, index, arguments.output, arguments.timeout)
        lines = record.read_text(encoding='utf-8').splitlines() if record.exists() else []
        results.append((scenario, [json.loads(line) for line in lines]))
    text = summary(results)
    (arguments.output / 'summary.md').write_text(text, encoding='utf-8')
    print(text)
    return 0 if all(records for _, records in results) else 1


if __name__ == '__main__':
    sys.exit(main())

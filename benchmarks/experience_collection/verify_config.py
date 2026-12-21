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
Verify the experience-collection configuration before any collection (05C C11).

Checks, without running a trial, that the declared collection
(``experience_collection.yaml``) still matches what the project owner
approved: the frozen adaptive controller 1.0.0 with only the initial
effort varied, the grids, the development split and repetition 0, seed
2026, 600 planned trials, and memory selection 1.0.0 unchanged. It records
the SHA-256 of every input file and whether a confirmation source is
authorised (the bench laser assessment, C06). It changes no file but its
output; it never sets the collection's status.

    python benchmarks/experience_collection/verify_config.py \
        --output results/experience_collection/config_verification.json
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType
from typing import Any

from grasping_control.application.adaptive_config import load_adaptive_config
from grasping_control.application.collection import check, load_collection_config, plan
from grasping_control.capabilities import load_capabilities
from grasping_control.memory.selection_config import load_selection_config
from grasping_simulation.experimental_scenarios import V2_FILE

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
ASSESSMENT = (
    REPOSITORY
    / 'results'
    / 'outcome_sensing'
    / 'targeted_validation'
    / 'authorisation_assessment.json'
)
# What the project owner approved for 05C (the brief), not read from the files.
APPROVED: dict[str, Any] = {
    'grids': {
        'franka_hand': (16.0, 18.0, 20.0, 22.0, 24.0),
        'robotiq_2f85': (2.0, 2.25, 2.5, 2.75, 3.0),
    },
    'memory_version': '1.0.0',
    'eligibility': {
        'min_similarity': 0.75,
        'min_coverage': 0.70,
        'min_confirmed_successes': 3,
        'initial_effort_band': 0.20,
    },
    'retrieval_k': 5,
    'seed': 2026,
    'repetitions': (0,),
    'trials_per_gripper': 300,
}


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _collect_module() -> ModuleType:
    spec = importlib.util.spec_from_file_location('experience_collect', HERE / 'collect.py')
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def verify(assessment: Path = ASSESSMENT) -> dict[str, object]:
    """Return the verification record; ``problems`` empty means the files match."""
    collect = _collect_module()
    catalog = load_capabilities()
    config = load_collection_config()
    adaptive = load_adaptive_config(catalog, collect.bench.DEFAULT_ADAPTIVE_CONFIG)
    selection = load_selection_config()
    band = float(selection.eligibility['initial_effort_band'])
    problems = check(config, adaptive, band)
    for gripper, grid in APPROVED['grids'].items():
        if tuple(config.grippers[gripper].initial_efforts) != grid:
            problems.append(f'{gripper}: grid differs from the approved {grid}')
    if selection.version != APPROVED['memory_version']:
        problems.append(f'memory selection {selection.version} is not 1.0.0')
    for key, value in APPROVED['eligibility'].items():
        if float(selection.eligibility[key]) != value:
            problems.append(f'memory {key} {selection.eligibility[key]} is not {value}')
    if selection.k != APPROVED['retrieval_k']:
        problems.append('memory retrieval k is not 5')
    if config.order_seed != APPROVED['seed']:
        problems.append(f'order seed {config.order_seed} is not 2026')
    if tuple(config.repetitions) != APPROVED['repetitions']:
        problems.append(f'repetitions {config.repetitions} are not (0,)')
    scenarios = {
        g: [s.scenario_id for s in collect.development_scenarios(g, config.repetitions)]
        for g in config.grippers
    }
    trials = plan(config, scenarios)
    per_gripper = {g: sum(t.gripper == g for t in trials) for g in config.grippers}
    for gripper, count in per_gripper.items():
        if count != APPROVED['trials_per_gripper']:
            problems.append(f'{gripper}: {count} planned trials, not 300')
    authorised = None
    if assessment.exists():
        authorised = bool(json.loads(assessment.read_text(encoding='utf-8'))['passed'])
    files = {
        'experience_collection.yaml': Path(config.source),
        'adaptive_controllers.yaml': Path(collect.bench.DEFAULT_ADAPTIVE_CONFIG),
        'memory_selection.yaml': Path(selection.source),
        'experimental_scenarios_v2.yaml': Path(V2_FILE),
        'task_inputs_v1.yaml': HERE / 'task_inputs_v1.yaml',
    }
    return {
        'verification': 'experience-collection-config-verification/1',
        'problems': problems,
        'collection': config.to_record(),
        'planned_trials': len(trials),
        'planned_per_gripper': per_gripper,
        'scenarios_per_gripper': {g: len(v) for g, v in scenarios.items()},
        'memory_selection': {
            'version': selection.version,
            'status': selection.status,
            'sha256': selection.sha256,
            'eligibility': dict(selection.eligibility),
            'retrieval_k': selection.k,
        },
        'adaptive': {
            'version': adaptive.version,
            'status': adaptive.status,
            'sha256': adaptive.sha256,
        },
        'sha256': {name: _sha256(path) for name, path in files.items()},
        'confirmation_source_authorised': authorised,
        'collection_may_run': not problems and authorised is True and config.status == 'approved',
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Write the verification record; exit 1 if the files depart from the approval."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    record = verify()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(record, indent=2, default=str) + '\n', encoding='utf-8')
    print(
        json.dumps(
            {
                k: record[k]
                for k in (
                    'problems',
                    'planned_trials',
                    'confirmation_source_authorised',
                    'collection_may_run',
                )
            }
        )
    )
    return 1 if record['problems'] else 0


if __name__ == '__main__':
    sys.exit(main())

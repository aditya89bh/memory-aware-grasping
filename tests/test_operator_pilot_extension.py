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
The operator pilot extension's design (05C C07).

The extension's trials are chosen from declared perturbations, never from
their own results; the package an operator receives carries no designed
category and no evaluator result. Annotation rows built here are SYNTHETIC
fixtures for the validation rules; they are not annotations.
"""

from __future__ import annotations

import csv
import importlib.util
import json
from pathlib import Path
import shutil
import sys
from types import ModuleType

import pytest

REPOSITORY = Path(__file__).resolve().parents[1]
SENSING = REPOSITORY / 'benchmarks' / 'outcome_sensing'
GRIPPERS = ('franka_hand', 'robotiq_2f85')


def _module(name: str, file: str) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, SENSING / file)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


pilot = _module('test_operator_pilot_extension_harness', 'operator_pilot.py')


def _used() -> dict[str, set[str]]:
    return {'franka_hand': {'cylinder_d30'}, 'robotiq_2f85': {'cylinder_d70'}}


def test_the_extension_covers_both_grippers_and_every_category() -> None:
    planned = pilot.choose_extension(GRIPPERS, _used())
    assert len(planned) == 16
    for gripper in GRIPPERS:
        mine = [p for p in planned if p[1].gripper == gripper]
        assert sorted(c for *_, c in mine) == sorted(pilot.CATEGORIES * 2)
        assert len({p[1].object_name for p in mine}) == 8  # eight different objects
        assert all(p[2] in pilot.validate.EFFORT_GRID[gripper] for p in mine)


def test_the_extension_ids_follow_the_first_sixteen() -> None:
    ids = [p[0] for p in pilot.choose_extension(GRIPPERS, _used())]
    assert sorted(ids) == [f'P{n}' for n in range(17, 33)]


def test_the_extension_is_reproducible_and_development_only() -> None:
    first = pilot.choose_extension(GRIPPERS, _used())
    assert [(p[0], p[1].scenario_id, p[2]) for p in first] == [
        (p[0], p[1].scenario_id, p[2]) for p in pilot.choose_extension(GRIPPERS, _used())
    ]
    for _, scenario, _, _ in first:
        development = {
            s.object_name for s in pilot.validate.development_scenarios(scenario.gripper)
        }
        assert scenario.object_name in development
        assert scenario.scenario_id.endswith(pilot.EXTENSION_TAG)
        assert '/r0/' in scenario.scenario_id


def test_objects_already_in_the_pilot_come_last() -> None:
    for _, scenario, _, _ in pilot.choose_extension(GRIPPERS, _used()):
        assert scenario.object_name not in _used()[scenario.gripper]


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_the_designed_loads_come_from_the_declared_perturbations(gripper: str) -> None:
    design = pilot.extension_design(gripper)
    declared = {p.name for p in pilot._targeted().declared_perturbations()[gripper]}
    assert design['retention'] == ['reference', 'reference']
    for category in ('drop', 'displacement', 'ambiguous'):
        assert set(design[category]) <= declared


@pytest.mark.parametrize(
    ('load', 'text'),
    [
        ('down_5n', 'downward pull 5 N'),
        ('down_80n', 'downward pull 80 N'),
        ('closing_40n', 'push 40 N toward one finger'),
        ('tilt_0p25nm', 'tilting torque 0.25 N m with a 5 N downward pull'),
    ],
)
def test_loads_are_described_without_outcome_words(load: str, text: str) -> None:
    assert pilot.load_text(load) == text
    for word in ('drop', 'fail', 'success', 'retain', 'ambiguous', 'displace'):
        assert word not in text


def test_annotations_must_cover_the_extension(tmp_path: Path) -> None:
    ids = [f'P{n:02d}' for n in range(1, 33)]
    path = tmp_path / 'annotations.csv'
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(pilot.COLUMNS)
        for pid in ids[:16]:  # only the first sixteen: incomplete
            writer.writerow(
                [pid, 'fixture', 'unknown', 'none', 'low', '2026-12-15T10:00:00+00:00', '']
            )
    with pytest.raises(pilot.AnnotationError):
        pilot.read_annotations(path, ids)


PILOT_OUTPUT = REPOSITORY / 'results' / 'outcome_sensing' / 'operator_pilot'


def _copy(tmp_path: Path) -> Path:

    output = tmp_path / 'pilot'
    shutil.copytree(PILOT_OUTPUT / 'package', output / 'package')
    (output / 'sealed').mkdir()
    shutil.copy(PILOT_OUTPUT / 'sealed' / 'pilot_map.json', output / 'sealed')
    return output


def test_the_recorded_package_is_blind() -> None:
    assert pilot.audit_package(PILOT_OUTPUT) == []


def test_the_audit_finds_a_sealed_value_in_the_package(tmp_path: Path) -> None:

    output = _copy(tmp_path)
    manifest_path = output / 'package' / 'manifest.json'
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    sealed = json.loads((output / 'sealed' / 'pilot_map.json').read_text(encoding='utf-8'))
    manifest['trials'][0]['category'] = 'drop'
    manifest['trials'][1]['load'] = sealed['map'][0]['trial_id']
    manifest_path.write_text(json.dumps(manifest), encoding='utf-8')
    (output / 'package' / 'evaluation_v2.jsonl').write_text('', encoding='utf-8')
    findings = '\n'.join(pilot.audit_package(output))
    assert "keys ['category']" in findings
    assert sealed['map'][0]['trial_id'] in findings
    assert 'evaluation_v2.jsonl' in findings


def test_the_audit_finds_a_changed_recording_or_filled_template(tmp_path: Path) -> None:
    output = _copy(tmp_path)
    (output / 'package' / 'P01_contact_sheet.png').write_bytes(b'not the recording')
    template = output / 'package' / 'annotations_template.csv'
    lines = template.read_text(encoding='utf-8').splitlines()
    lines[1] = lines[1].split(',')[0] + ',someone,success,none,high,,'
    template.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    findings = '\n'.join(pilot.audit_package(output))
    assert 'P01_contact_sheet.png: missing or not the recorded file' in findings
    assert 'the template is not blank' in findings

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
Vendored third-party models are complete, unmodified and licensed.

Each directory under mjcf/third_party/<source>/<model>/ carries the upstream
licence and a PROVENANCE.md with the upstream revision and the SHA-256 of
every vendored file.
"""

import hashlib
from pathlib import Path
import re

import mujoco
import pytest
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PACKAGE_ROOT.parents[2]
THIRD_PARTY = PACKAGE_ROOT / 'mjcf' / 'third_party'
MENAGERIE_MODELS = ('franka_emika_panda', 'robotiq_2f85')
CHECKSUM_LINE = re.compile(r'^([0-9a-f]{64})  (\S+)$')


def _checksums(model_dir: Path) -> dict[str, str]:
    text = (model_dir / 'PROVENANCE.md').read_text(encoding='utf-8')
    return {
        match.group(2): match.group(1)
        for line in text.splitlines()
        if (match := CHECKSUM_LINE.match(line))
    }


@pytest.mark.parametrize('model', MENAGERIE_MODELS)
def test_vendored_files_match_recorded_checksums(model: str) -> None:
    model_dir = THIRD_PARTY / 'menagerie' / model
    recorded = _checksums(model_dir)
    assert recorded, 'no checksums recorded'
    vendored = {
        str(path.relative_to(model_dir))
        for path in model_dir.rglob('*')
        if path.is_file() and path.name != 'PROVENANCE.md'
    }
    assert vendored == set(recorded), 'vendored files and recorded checksums differ'
    for name, digest in recorded.items():
        actual = hashlib.sha256((model_dir / name).read_bytes()).hexdigest()
        assert actual == digest, f'{name} was modified'


@pytest.mark.parametrize('model', MENAGERIE_MODELS)
def test_licence_is_vendored(model: str) -> None:
    model_dir = THIRD_PARTY / 'menagerie' / model
    assert (model_dir / 'LICENSE').is_file()
    assert 'LICENSE' in _checksums(model_dir)


@pytest.mark.parametrize('model', MENAGERIE_MODELS)
def test_provenance_revision_matches_dependency_pin(model: str) -> None:
    with (REPO_ROOT / 'dependencies.yaml').open(encoding='utf-8') as stream:
        pinned = yaml.safe_load(stream)['models']['mujoco_menagerie']['commit']
    provenance = (THIRD_PARTY / 'menagerie' / model / 'PROVENANCE.md').read_text(encoding='utf-8')
    assert f'`{pinned}`' in provenance


def test_franka_hand_scene_loads() -> None:
    model = mujoco.MjModel.from_xml_path(str(PACKAGE_ROOT / 'mjcf' / 'franka_hand' / 'scene.xml'))
    joints = {model.joint(i).name for i in range(model.njnt)}
    assert joints == {'finger_joint1', 'finger_joint2'}
    assert [model.actuator(i).name for i in range(model.nu)] == ['actuator8']
    # The shared world's physics options apply.
    assert model.opt.timestep == pytest.approx(0.002)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # Mounted above the floor with the fingers below the hand body.
    assert data.body('left_finger').xpos[2] < data.body('hand').xpos[2]


def test_robotiq_2f85_scene_loads() -> None:
    model = mujoco.MjModel.from_xml_path(str(PACKAGE_ROOT / 'mjcf' / 'robotiq_2f85' / 'scene.xml'))
    joints = {model.joint(i).name for i in range(model.njnt)}
    expected = {
        f'{side}_{part}_joint'
        for side in ('left', 'right')
        for part in ('driver', 'coupler', 'spring_link', 'follower')
    }
    assert joints == expected
    assert [model.actuator(i).name for i in range(model.nu)] == ['fingers_actuator']
    assert model.opt.timestep == pytest.approx(0.002)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # Mounted with the fingers below the base, above the floor.
    assert 0.0 < data.site('pinch').xpos[2] < data.body('base').xpos[2]

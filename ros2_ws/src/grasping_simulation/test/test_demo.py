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

"""Rendering demo: output files, image format and content (MUJOCO_GL=egl)."""

from pathlib import Path
import shutil
import struct
import zlib

from grasping_simulation import demo
import numpy as np
from numpy.typing import NDArray
import pytest

MJCF = Path(__file__).resolve().parents[1] / 'mjcf'
SETTINGS = demo.DemoSettings(width=64, height=48, fps=5)


def _read_png(path: Path) -> NDArray[np.uint8]:
    """Decode a PNG written by demo.write_png (8-bit RGB, no filtering)."""
    data = path.read_bytes()
    assert data[:8] == b'\x89PNG\r\n\x1a\n'
    width, height = struct.unpack('>II', data[16:24])
    idat_length = struct.unpack('>I', data[33:37])[0]
    assert data[37:41] == b'IDAT'
    first, last = 41, 41 + idat_length
    raw = zlib.decompress(data[first:last])
    rows = np.frombuffer(raw, dtype=np.uint8).reshape(height, 1 + 3 * width)
    assert not rows[:, 0].any()
    return rows[:, 1:].reshape(height, width, 3)


def test_png_round_trip(tmp_path: Path) -> None:
    rng = np.random.default_rng(0)
    image = rng.integers(0, 256, size=(7, 5, 3), dtype=np.uint8)
    demo.write_png(tmp_path / 'image.png', image)
    np.testing.assert_array_equal(_read_png(tmp_path / 'image.png'), image)


def test_demo_renders_both_grippers(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(shutil, 'which', lambda _: None)  # no video: deterministic output
    written = demo.render_demo(tmp_path, ['cylinder_d30'], SETTINGS, MJCF)
    frames = sorted((tmp_path / 'cylinder_d30').glob('frame_*.png'))
    expected = sum(round(duration * SETTINGS.fps) for _, duration, *_ in demo.PHASES)
    assert len(frames) == expected
    assert set(written) == {*frames, tmp_path / 'summary.png'}
    frame = _read_png(frames[-1])
    assert frame.shape == (SETTINGS.height, 2 * SETTINGS.width, 3)
    # Both halves show a scene, and the gripper moved between first and last frame.
    split = SETTINGS.width
    for half in (frame[:, :split], frame[:, split:]):
        assert half.std() > 5
    assert np.abs(_read_png(frames[0]).astype(int) - frame).sum() > 0
    summary = _read_png(tmp_path / 'summary.png')
    assert summary.shape == (SETTINGS.height, 2 * len(demo.PHASES) * SETTINGS.width, 3)


@pytest.mark.skipif(shutil.which('ffmpeg') is None, reason='ffmpeg not installed')
def test_video_is_encoded_when_ffmpeg_is_installed(tmp_path: Path) -> None:
    written = demo.render_demo(tmp_path, ['cube_40'], SETTINGS, MJCF)
    video = tmp_path / 'cube_40.mp4'
    assert video in written
    assert video.stat().st_size > 0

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
Render both simulated grippers grasping the shared test objects.

For each object, both grippers run the same scripted trial in the MuJoCo
Python bindings: hold open, close fully, hold, then remove the pedestal
and keep holding. Each frame shows the Franka hand (left, seen along its
closing axis from the side camera) next to the Robotiq 2F-85 (right, from
the front camera). Output, written to ``--output``:

- ``<object>/frame_NNNN.png``: the frame sequence;
- ``<object>.mp4``: the same as a video, only if ffmpeg is installed;
- ``summary.png``: one row per object, columns open / closed / pedestal
  removed (Franka, then Robotiq).

Rendering is offscreen; without a display set MUJOCO_GL=egl. Example:

    MUJOCO_GL=egl python3 -m grasping_simulation.demo --output /tmp/grasp_demo

The output is generated, not stored in the repository.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import zlib

from grasping_simulation import scenes
import numpy as np
from numpy.typing import NDArray

CAMERAS = {'franka_hand': 'side', 'robotiq_2f85': 'front'}
CLOSED = {'franka_hand': 0.0, 'robotiq_2f85': 0.8}
# Phases of the trial: (name, duration in s, gripper closed, pedestal present).
PHASES = (('open', 0.3, False, True), ('closed', 1.5, True, True), ('held', 1.5, True, False))


@dataclass(frozen=True)
class DemoSettings:
    """Image size and frame rate."""

    width: int = 480
    height: int = 360
    fps: int = 30


def write_png(path: Path, image: NDArray[np.uint8]) -> None:
    """Write an RGB image as PNG (standard library only)."""
    height, width, channels = image.shape
    if channels != 3:
        raise ValueError('expected an RGB image')
    raw = b''.join(b'\x00' + image[row].tobytes() for row in range(height))

    def chunk(kind: bytes, data: bytes) -> bytes:
        body = kind + data
        return struct.pack('>I', len(data)) + body + struct.pack('>I', zlib.crc32(body))

    header = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    path.write_bytes(
        b'\x89PNG\r\n\x1a\n'
        + chunk(b'IHDR', header)
        + chunk(b'IDAT', zlib.compress(raw, 6))
        + chunk(b'IEND', b'')
    )


def _trial_frames(
    gripper: str,
    object_name: str,
    settings: DemoSettings,
    directory: Path,
    mjcf_dir: Path | None,
) -> tuple[list[NDArray[np.uint8]], dict[str, NDArray[np.uint8]]]:
    """Run the scripted trial; return all frames and the last frame of each phase."""
    config = scenes.GRIPPERS[gripper]
    frames: list[NDArray[np.uint8]] = []
    phase_ends: dict[str, NDArray[np.uint8]] = {}
    with scenes.headless_scene(gripper, object_name, directory, mjcf_dir) as sim:
        pedestal = sim.model.geom('pedestal').id
        open_ctrl = float(sim.data.actuator(config.actuator).ctrl[0])
        for name, duration, closed, pedestal_present in PHASES:
            sim.data.actuator(config.actuator).ctrl[0] = CLOSED[gripper] if closed else open_ctrl
            if not pedestal_present:
                sim.model.geom_contype[pedestal] = 0
                sim.model.geom_conaffinity[pedestal] = 0
                sim.model.geom_rgba[pedestal, 3] = 0.0
            for _ in range(round(duration * settings.fps)):
                sim.step_for(1.0 / settings.fps)
                frames.append(
                    sim.render(CAMERAS[gripper], width=settings.width, height=settings.height)
                )
            phase_ends[name] = frames[-1]
    return frames, phase_ends


def _encode_video(frame_dir: Path, fps: int, output: Path) -> bool:
    """Encode the PNG sequence with ffmpeg if it is installed; return whether it was."""
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        return False
    subprocess.run(
        [
            ffmpeg, '-y', '-loglevel', 'error', '-framerate', str(fps),
            '-i', str(frame_dir / 'frame_%04d.png'),
            '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '23', str(output),
        ],
        check=True,
    )  # fmt: skip
    return True


def render_demo(
    output: Path,
    objects: list[str] | None = None,
    settings: DemoSettings | None = None,
    mjcf_dir: Path | None = None,
) -> list[Path]:
    """Render the demo into ``output``; return the files written."""
    settings = settings or DemoSettings()
    objects = objects or sorted(scenes.OBJECTS)
    output.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    summary_rows = []
    with tempfile.TemporaryDirectory() as scene_dir:
        for object_name in objects:
            franka, franka_ends = _trial_frames(
                'franka_hand', object_name, settings, Path(scene_dir), mjcf_dir
            )
            robotiq, robotiq_ends = _trial_frames(
                'robotiq_2f85', object_name, settings, Path(scene_dir), mjcf_dir
            )
            frame_dir = output / object_name
            frame_dir.mkdir(exist_ok=True)
            for index, (left, right) in enumerate(zip(franka, robotiq, strict=True)):
                path = frame_dir / f'frame_{index:04d}.png'
                write_png(path, np.concatenate([left, right], axis=1))
                written.append(path)
            video = output / f'{object_name}.mp4'
            if _encode_video(frame_dir, settings.fps, video):
                written.append(video)
            phases = [name for name, *_ in PHASES]
            summary_rows.append(
                np.concatenate(
                    [franka_ends[name] for name in phases]
                    + [robotiq_ends[name] for name in phases],
                    axis=1,
                )
            )
    summary = output / 'summary.png'
    write_png(summary, np.concatenate(summary_rows, axis=0))
    written.append(summary)
    return written


def main(argv: list[str] | None = None) -> None:
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description='Render both grippers grasping test objects.')
    parser.add_argument('--output', type=Path, required=True, help='output directory')
    parser.add_argument(
        '--objects', nargs='+', choices=sorted(scenes.OBJECTS), help='objects (default: all)'
    )
    parser.add_argument('--width', type=int, default=DemoSettings.width, help='pixels per view')
    parser.add_argument('--height', type=int, default=DemoSettings.height, help='pixels')
    parser.add_argument('--fps', type=int, default=DemoSettings.fps, help='frames per second')
    parser.add_argument('--mjcf', type=Path, default=None, help='package mjcf directory')
    arguments = parser.parse_args(argv)
    settings = DemoSettings(arguments.width, arguments.height, arguments.fps)
    written = render_demo(arguments.output, arguments.objects, settings, arguments.mjcf)
    print(f'wrote {len(written)} files to {arguments.output}')


if __name__ == '__main__':
    main()

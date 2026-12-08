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
Render the force-actuated grippers at different speed and effort limits.

Two short demos per gripper, each with three runs side by side (left to
right, increasing value). Every run is its own headless simulation with the
replica of the position loop (grasping_simulation.force_control), the same
loop the gripper command gateway drives through ROS 2:

- **speed**: closing from open without an object at three speed limits
  (Franka 0.01, 0.05, 0.1 m/s; Robotiq 0.2, 1.0, 1.5 rad/s), default effort;
- **effort**: closing on ``cylinder_d50`` at the default speed with three
  effort limits (Franka 5, 20, 60 N; Robotiq 0.5, 2.5, 5 N*m); then the
  pedestal is removed and a 5 N downward load is applied to the object, so
  a weak grasp loses it.

Output, written to ``--output``:

- ``<gripper>_<demo>.mp4``: the video (needs ffmpeg);
- ``<gripper>_<demo>.png``: the last frame;
- ``summary.json``: per run, the inputs and what was measured (simulator
  ground truth: final joint position, time to 90 % of the travel, object
  drop).

    MUJOCO_GL=egl python3 -m grasping_simulation.parameter_demo --output /tmp/parameter_demo

The output is generated, not stored in the repository.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import tempfile

from grasping_simulation import demo, scenes
from grasping_simulation.force_control import CONTROL_PERIOD, load_gains, RampController
import numpy as np
from numpy.typing import NDArray

FPS = 25
STEPS_PER_FRAME = round(1.0 / (FPS * CONTROL_PERIOD))  # control periods per frame
STROKE = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.8)}  # (open, closed)
SPEEDS = {'franka_hand': (0.01, 0.05, 0.1), 'robotiq_2f85': (0.2, 1.0, 1.5)}
EFFORTS = {'franka_hand': (5.0, 20.0, 60.0), 'robotiq_2f85': (0.5, 2.5, 5.0)}
DEFAULT_SPEED = {'franka_hand': 0.05, 'robotiq_2f85': 1.0}
DEFAULT_EFFORT = {'franka_hand': 20.0, 'robotiq_2f85': 5.0}
OBJECT = 'cylinder_d50'
LOAD = 5.0  # N, downward on the object after the pedestal is removed
SPEED_DURATION = 4.5  # s: the slowest ramp takes 4 s
CLOSE_DURATION = 1.5  # s, effort demo, before the pedestal is removed
HOLD_DURATION = 1.5  # s, effort demo, with the load


@dataclass(frozen=True)
class Run:
    """One rendered run and what was measured."""

    gripper: str
    demo: str
    speed: float
    effort: float
    object_name: str | None
    final_position: float
    motion_time: float  # s to 90 % of the travel made
    drop: float | None  # m, object fall after the pedestal was removed


def _run(
    gripper: str,
    name: str,
    speed: float,
    effort: float,
    size: tuple[int, int],
    directory: Path,
    mjcf_dir: Path | None,
    config_dir: Path,
) -> tuple[list[NDArray[np.uint8]], Run]:
    """Run one variant; return its frames and measurement."""
    joint = scenes.GRIPPERS[gripper].actuator
    camera = demo.CAMERAS[gripper]
    opened, closed = STROKE[gripper]
    object_name = OBJECT if name == 'effort' else None
    gains = load_gains(config_dir / gripper / 'pids.yaml', joint)
    width, height = size
    frames: list[NDArray[np.uint8]] = []
    with scenes.headless_scene(gripper, object_name, directory, mjcf_dir, 'force_pid') as sim:
        controller = RampController(sim, joint, gains)
        controller.effort = effort
        fastest = max(SPEEDS[gripper])
        controller.move(opened, fastest, abs(opened - controller.position()) / fastest + 0.5)

        def record(duration: float) -> list[tuple[float, float]]:
            samples = []
            for index, (time, _, position) in enumerate(controller.ramp(closed, speed, duration)):
                samples.append((time, position))
                if index % STEPS_PER_FRAME == 0:
                    frames.append(sim.render(camera, width=width, height=height))
            return samples

        start = sim.time
        samples = record(SPEED_DURATION if name == 'speed' else CLOSE_DURATION)
        drop = None
        if object_name is not None:
            pedestal = sim.model.geom('pedestal').id
            sim.model.geom_contype[pedestal] = 0
            sim.model.geom_conaffinity[pedestal] = 0
            sim.model.geom_rgba[pedestal, 3] = 0.0
            before = float(sim.data.body('object').xpos[2])
            sim.data.xfrc_applied[sim.model.body('object').id, 2] = -LOAD
            record(HOLD_DURATION)
            drop = before - float(sim.data.body('object').xpos[2])
        final = controller.position()
        level = opened + 0.9 * (samples[-1][1] - opened)
        direction = 1.0 if closed > opened else -1.0
        motion_time = next(t for t, p in samples if (p - level) * direction >= 0) - start
        return frames, Run(
            gripper, name, speed, effort, object_name, final, round(motion_time, 3), drop
        )


def render_parameter_demos(
    output: Path,
    grippers: list[str] | None = None,
    size: tuple[int, int] = (320, 240),
    mjcf_dir: Path | None = None,
    config_dir: Path | None = None,
) -> tuple[list[Path], list[Run]]:
    """Render both demos for each gripper into ``output``; return files and runs."""
    mjcf = mjcf_dir or scenes.mjcf_directory()
    config = config_dir or mjcf.parent / 'config'
    output.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    runs: list[Run] = []
    with tempfile.TemporaryDirectory() as scratch:
        for gripper in grippers or sorted(scenes.GRIPPERS):
            variants = {
                'speed': [(value, DEFAULT_EFFORT[gripper]) for value in SPEEDS[gripper]],
                'effort': [(DEFAULT_SPEED[gripper], value) for value in EFFORTS[gripper]],
            }
            for name, inputs in variants.items():
                panels = []
                for speed, effort in inputs:
                    frames, run = _run(
                        gripper, name, speed, effort, size, Path(scratch), mjcf, config
                    )
                    panels.append(frames)
                    runs.append(run)
                frame_dir = Path(scratch) / f'{gripper}_{name}'
                frame_dir.mkdir()
                for index, row in enumerate(zip(*panels, strict=True)):
                    demo.write_png(frame_dir / f'frame_{index:04d}.png', np.concatenate(row, 1))
                still = output / f'{gripper}_{name}.png'
                demo.write_png(still, np.concatenate([panel[-1] for panel in panels], 1))
                written.append(still)
                video = output / f'{gripper}_{name}.mp4'
                if demo.encode_video(frame_dir, FPS, video):
                    written.append(video)
    summary = output / 'summary.json'
    summary.write_text(json.dumps([asdict(run) for run in runs], indent=1) + '\n', 'utf-8')
    written.append(summary)
    return written, runs


def main(argv: list[str] | None = None) -> None:
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description='Render speed and effort demos.')
    parser.add_argument('--output', type=Path, required=True, help='output directory')
    parser.add_argument('--gripper', action='append', choices=sorted(scenes.GRIPPERS))
    parser.add_argument('--width', type=int, default=320, help='pixels per run')
    parser.add_argument('--height', type=int, default=240, help='pixels')
    parser.add_argument('--mjcf', type=Path, default=None, help='package mjcf directory')
    parser.add_argument('--config', type=Path, default=None, help='package config directory')
    arguments = parser.parse_args(argv)
    written, _ = render_parameter_demos(
        arguments.output,
        arguments.gripper,
        (arguments.width, arguments.height),
        arguments.mjcf,
        arguments.config,
    )
    print(f'wrote {len(written)} files to {arguments.output}')


if __name__ == '__main__':
    main()

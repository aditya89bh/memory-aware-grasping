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
Where the actuated joints come to rest against their stops (headless).

For each gripper, loads the force_pid scene without an object and drives
the actuator with a constant force or torque, closing and opening, for
``--duration`` s of simulated time; records the final position of every
interface joint and how far it lies beyond the MJCF joint range. A
constant actuator output is the worst case: the position controller of
the ROS 2 simulation reduces its output as the joint nears its reference.

Evidence for the stop tolerances of the application adapters
(grasping_control.adapters, POSITION_STOP_TOLERANCE) and for the Robotiq
opening saturation. Evaluation tooling only: reads the simulator state.

    python benchmarks/observation_validity/stops.py --output results/observation_validity
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import json
from pathlib import Path
import tempfile

from grasping_simulation import scenes

# Actuator outputs, in the actuator's unit (Franka tendon force N, Robotiq
# driver torque N*m), up to the MJCF force range.
OUTPUTS = {'franka_hand': (5.0, 20.0, 50.0, 100.0), 'robotiq_2f85': (0.5, 1.25, 2.5, 5.0)}
# The actuator output sign that closes the gripper.
CLOSING_SIGN = {'franka_hand': -1.0, 'robotiq_2f85': 1.0}


def measure(gripper: str, output: float, closing: bool, duration: float) -> dict[str, object]:
    """Return the resting positions under a constant actuator ``output``."""
    ranges = scenes.joint_ranges(gripper)
    sign = CLOSING_SIGN[gripper] * (1.0 if closing else -1.0)
    with tempfile.TemporaryDirectory() as directory:
        sim = scenes.headless_scene(gripper, None, Path(directory), actuation='force_pid')
        sim.data.actuator(scenes.GRIPPERS[gripper].actuator).ctrl[0] = sign * output
        sim.step_for(duration)
        joints = {}
        for name, (low, high) in ranges.items():
            position = float(sim.data.joint(name).qpos[0])
            joints[name] = {
                'position': position,
                'range': [low, high],
                'beyond_range': max(low - position, position - high, 0.0),
            }
        sim.close()
    return {
        'gripper': gripper,
        'direction': 'close' if closing else 'open',
        'actuator_output': output,
        'duration_s': duration,
        'joints': joints,
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Run every gripper, output and direction; write stops.json."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    parser.add_argument('--duration', type=float, default=2.0)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    records = []
    for gripper, outputs in OUTPUTS.items():
        for output in outputs:
            for closing in (True, False):
                record = measure(gripper, output, closing, args.duration)
                records.append(record)
                beyond = {k: round(v['beyond_range'], 6) for k, v in record['joints'].items()}  # type: ignore[attr-defined]
                print(f'{gripper} {record["direction"]} {output}: beyond range {beyond}')
    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / 'stops.json'
    path.write_text(json.dumps({'records': records}, indent=2) + '\n', encoding='utf-8')
    print(f'wrote {path}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

# Multi-gripper rendering demo

`grasping_simulation.demo` renders the Franka hand and the Robotiq 2F-85
grasping every shared test object, side by side, offscreen with the MuJoCo
Python bindings. Renders are generated on demand and are **not** stored in
the repository.

## Reproduce

From the repository root, with the dev virtualenv active and the workspace
built (`scripts/check.sh --ros` or `colcon build` in `ros2_ws`):

```bash
source /opt/ros/jazzy/setup.bash
```

```bash
source ros2_ws/install/setup.bash
```

```bash
MUJOCO_GL=egl python3 -m grasping_simulation.demo --output /tmp/grasp_demo
```

Options: `--objects cylinder_d50 cube_40` (default: all four),
`--width`/`--height` (pixels per gripper view, default 480 × 360), `--fps`
(default 30). All four objects take about 50 s.

Output in the chosen directory:

| File | Content |
|---|---|
| `<object>/frame_NNNN.png` | frame sequence; left: Franka hand (camera `side`), right: Robotiq 2F-85 (camera `front`) |
| `<object>.mp4` | the same as H.264 video, written only if `ffmpeg` is installed (it is not a project dependency) |
| `summary.png` | one row per object; columns: Franka open, closed, pedestal removed, then the same for the Robotiq |

## Scripted trial

Identical for both grippers and every object (simulation time):

1. 0.3 s open, the object resting on its pedestal;
2. 1.5 s with the gripper commanded fully closed (Franka 0 m, Robotiq
   0.8 rad);
3. 1.5 s still closed, with the pedestal removed (made non-colliding and
   invisible), so the object is held by the fingers alone.

What the renders show corresponds to the tested behaviour in
`franka-hand.md` and `robotiq-2f85.md` ("Rigid object contact"): the Franka
fingers stop at the object; the Robotiq linkage wraps around the larger
cylinders; the objects stay in the grasp after the pedestal is removed (the
Robotiq's slow slip on the 50 and 70 mm cylinders, at most a few
millimetres, is barely visible at this scale).

## The same scene through ROS 2

The demo runs the physics directly. To drive the same scene through
ROS 2 instead (with a viewer window if a display is available):

```bash
ros2 launch grasping_simulation simulation.launch.py system:=robotiq_2f85 object:=cylinder_d50 headless:=false
```

```bash
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {position: [0.8]}}"
```

## Verified (`test/test_demo.py`)

PNG encoding round-trips; a demo run writes the expected number of frames
of the expected size, both views show a scene, the frames change over the
trial and the summary has one column per phase and gripper. Video encoding
is tested only where `ffmpeg` is installed (skipped in CI).

## Speed and effort demos (assignment 02)

`grasping_simulation.parameter_demo` renders the force-actuated grippers
(`force_pid`) at three speed limits and three effort limits. Each video
shows three runs side by side, left to right in increasing order:

| Video | Runs | Scenario |
|---|---|---|
| `<gripper>_speed.mp4` | Franka 0.01, 0.05, 0.1 m/s; Robotiq 0.2, 1.0, 1.5 rad/s (default effort) | close from open without an object, 4.5 s |
| `<gripper>_effort.mp4` | Franka 5, 20, 60 N; Robotiq 0.5, 2.5, 5 N·m (default speed) | close on `cylinder_d50` for 1.5 s, then the pedestal is removed and a 5 N downward load is applied for 1.5 s |

```bash
MUJOCO_GL=egl python3 -m grasping_simulation.parameter_demo --output /tmp/parameter_demo
```

It writes the four videos (needs `ffmpeg`), a still of each video's last
frame, and `summary.json` with each run's inputs and measured result. It
takes about 1 minute. The runs use the headless replica of the position
loop, the same one the benchmarks use, not the ROS 2 graph. As with the
other renders, the videos are generated and not stored in the repository
(`videos/README.md`: no binary storage has been decided).
`test/test_parameter_demo.py` checks the output and that the runs show the
parameter effects (faster limits move faster; the lowest effort loses the
loaded object, the others hold it).

## Conventional grasping application (assignment 03B)

`scripts/demo_conventional_grasping.py` runs the conventional grasping
application through ROS 2: for each scenario it launches
`conventional_grasp.launch.py` (force_pid simulation, gateway and the
`conventional_grasp` node) in its own ROS 2 domain, with one trial and a
release, and writes the application's records and a summary table. Nothing
binary is written, and nothing is stored in the repository.

```bash
python scripts/demo_conventional_grasping.py --output /tmp/conventional_demo
```

`--scenario <name>` (repeatable) runs some scenarios only. All four take
about 20 s.

| Scenario | Gripper | Simulated object | Declared category |
|---|---|---|---|
| `franka-cylinder` | Franka hand | `cylinder_d50` | medium |
| `robotiq-cylinder` | Robotiq 2F-85 | `cylinder_d50` | medium |
| `franka-empty` | Franka hand | none | small |
| `robotiq-empty` | Robotiq 2F-85 | none | small |

Output: `<scenario>.jsonl` (the application's trial records),
`<scenario>.log` (the launch output) and `summary.md`. A run on the
assignment's final code gave:

| Scenario | Commands | Grasp aperture (application reading) | Application outcome |
|---|---|---|---|
| `franka-cylinder` | open, grasp, release succeeded (the grasp stalled on the object) | 49.0 mm (measured) | unknown |
| `robotiq-cylinder` | open, grasp, release succeeded (stalled) | 50.8 mm (estimated) | unknown |
| `franka-empty` | open, grasp, release succeeded | about 0 mm (measured; −1.2 mm in one run) | failure |
| `robotiq-empty` | open, grasp, release succeeded | 0.1 mm (estimated) | unknown |

How to read it:

- The simulated object is set up by the demo; the application receives only
  the declared category.
- Command statuses are execution results. A completed grasp, or one that
  stalled on the object, is **not** a successful grasp, and the demo makes
  no such claim.
- The application outcome is the application's own classification from its
  own evidence. With an object between the fingers it has no evidence about
  the object, so the outcome is `unknown`. The Franka's empty closure is a
  `failure` because its measured aperture shows nothing between the
  fingers. The Robotiq's aperture is an estimate, so the same situation
  stays `unknown`.
- None of this is an evaluator label. Independent retention under load is
  measured separately, by the evaluator, in
  `results/conventional_baseline_tuning/` (headless replica of the
  trajectory backend).

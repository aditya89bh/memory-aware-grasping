# Simulation foundation: validation results

- Branch: `engineering/simulation-foundation` (not merged into `main`)
- Date: 2026-12-07
- Scope: MuJoCo and ROS 2 simulation foundation for the Franka hand and the
  Robotiq 2F-85. Out of scope and not implemented: experience memory,
  retrieval, adaptive grasping policies, cross-gripper learning, final
  application messages/actions, grasp-pose generation, new mechanical designs.

## Environment and dependency versions

| Component | Version |
|---|---|
| OS / ROS 2 | Ubuntu 24.04, ROS 2 Jazzy (apt) |
| Python | 3.12 (dev virtualenv with system site packages) |
| MuJoCo C++ (`ros-jazzy-mujoco-vendor` 0.1.2) | 3.12.0 |
| MuJoCo Python bindings (PyPI) | 3.12.0 |
| `mujoco_ros2_control`, `-msgs` | 0.1.4 |
| `controller_manager` | 4.50.0 |
| `joint_state_broadcaster`, `parallel_gripper_controller`, `position_controllers` | 4.43.1 |
| `xacro` / `robot_state_publisher` | 2.1.1 / 3.3.4 |
| MuJoCo Menagerie (Franka hand Apache-2.0, Robotiq 2F-85 BSD-2-Clause) | commit `526cc497b73413ecd990200b926be9357c6e6b26` |

Pins live in `dependencies.yaml` and `requirements.txt` and are enforced by
`tests/test_dependency_smoke.py`; rationale in
`docs/design-decisions/0002-simulation-dependencies.md`.

## Test results

Run with `scripts/check.sh --ros` (ruff, mypy, repository pytest, colcon
build, all package tests, ament linters) at commit `83ffb29`:

- repository tests (`tests/`): 60 passed;
- `grasping_simulation` (colcon): 331 tests, 0 errors, 0 failures,
  0 skipped (ctest skips none; `test_demo`'s video test runs only where
  ffmpeg is installed and ran here).

| Area | Test files | Tests |
|---|---|---|
| World, headless runner, third-party model provenance | `test_world_model`, `test_headless`, `test_third_party_models` | 23 |
| Franka hand model / description | `test_franka_hand_model`, `test_franka_hand_description` | 16 |
| Robotiq 2F-85 model / description | `test_robotiq_model`, `test_robotiq_description` | 19 |
| ros2_control backend, lifecycle, launch failures | `test_ros2_control_backend`, `test_simulation_lifecycle`, `test_launch_failures` | 14 |
| Franka through ROS 2 | `test_franka_hand_ros`, `test_franka_command_response`, `test_franka_feedback` | 20 |
| Robotiq through ROS 2 | `test_robotiq_ros`, `test_robotiq_command_response`, `test_robotiq_feedback` | 22 |
| Grasp objects and rigid contact | `test_grasp_objects`, `test_franka_object_contact(_ros)`, `test_robotiq_object_contact(_ros)` | 53 |
| Evaluator ground truth isolation | `test_evaluator_ground_truth` (both grippers) | 14 |
| Multi-gripper integration | `test_multi_gripper_integration` (both grippers) | 18 |
| Regression baseline | `test_regression` | 14 |
| Rendering demo | `test_demo` | 3 |

Launch tests and `test_launch_failures` run on isolated ROS domains. The
package's ROS 2 tests take about 2.5 min; the longest are the multi-gripper
integration (31 s) and the command-response tests (19–23 s).

CI (`.github/workflows/ci.yml`, fresh `ubuntu:24.04` container, setup
script plus `scripts/check.sh --ros`) runs on the newest commit of each
push. From `d6d1596` to `83ffb29` it ran on 18 commits and passed on all
but `afe50a4` (see "Deviations"); commits pushed together with a later one
(`ba03b14`, `8fda922`, `41e4e61`, `1c1a54f`, `ef48201`, `0172fa0`,
`453c6f4`) were not run individually. Before `d6d1596`, CI failed from the
first package commit (`d1a31ac`) on because `make` was missing.

## Verified capabilities

| Capability | Franka hand | Robotiq 2F-85 |
|---|---|---|
| Source model | Menagerie, unmodified; derived actuator for ROS 2 (joint units) | Menagerie, unmodified; derived actuator for ROS 2 (joint units) |
| Command | `ParallelGripperCommand` position, `finger_joint1` 0–0.04 m (per finger) | `ParallelGripperCommand` position, `left_driver_joint` 0–0.8 rad |
| Free stroke | full close ≈0.31 s (motion onset to tolerance) | close to 0.75 rad 0.43 s, open 0.48 s; empty pads meet at 0.781 rad |
| Speed / effort in the goal | ignored (no simulated input) | ignored (no simulated input) |
| Stall on an object | stops at the object's half width; `stalled: true` | stops at a width-dependent driver angle; `stalled: true` (threshold 0.05 rad/s) |
| Grip force (simulated, not observable) | servo force 0.73–1.75 N per finger, 2 N max | 33–43 N per pad (5 N actuator × linkage) |
| Holding without the pedestal | all four objects | cube and 30 mm cylinder; 50/70 mm cylinders slip slowly (2–3 mm in 4 s) |
| Adaptive behaviour | n/a (parallel) | wraps around wide objects; parallel pads in free motion |
| Feedback on `/joint_states` | both finger positions | driver position |
| Feedback unavailable | velocity, effort, force, action feedback, temperature | velocity, effort, motor current, object status (gOBJ), action feedback |

Details: `franka-hand.md`, `robotiq-2f85.md`, `grasp-objects.md`,
`integration.md`. The rigid-contact values are simulation results and have
not been compared with the real grippers.

## Demo assets

Generated on demand, not committed (`demo.md`):

```bash
MUJOCO_GL=egl python3 -m grasping_simulation.demo --output /tmp/grasp_demo
```

At `83ffb29` this wrote 401 files in 51 s: 4 × 100 frames (960 × 360),
four MP4 videos (28–35 KB each, ffmpeg present) and `summary.png`; 16 MB in
total.

## Deviations from the work plan

- Extra commits, each fixing something found after an earlier commit:
  `d6d1596` (install `make`; CI had failed since the first package commit),
  `41e4e61` (launch tests robust to asynchronous publishing),
  `f4fa066` and `ef48201` (flaky Franka response timing; flake8).
- `afe50a4` (Franka feedback) was pushed with 4 failing tests because the
  local check result was not gated correctly; `f4fa066` fixed them. Since
  then every commit is made only after `scripts/check.sh --ros` exits 0.
- Commit 29 raised the Robotiq `stall_velocity_threshold` from 0.001 to
  0.05 rad/s: with the 50 mm cylinder the driver chatters and the stall was
  never detected.
- Commit 30 isolates ground truth by namespace and a test, not by access
  control; the remap makes `controller_manager` log a deprecation warning
  about remapping arguments.
- No C++ was introduced, so clang-tidy has nothing to check.
- The large-file pre-commit check excludes the vendored third-party meshes
  (two STLs > 1 MB), which are kept unmodified with their checksums.

## Limitations

- Grip force is set by position servos and does not match the real
  grippers' force control; goal speed and effort have no effect.
- `parallel_gripper_controller` 4.43.1: no action feedback; result effort
  is always 0; out-of-range and NaN goals are accepted (NaN closes the
  Franka hand, opens the Robotiq); goals sent to an inactive controller
  never finish.
- Contact is soft: the Robotiq pushes objects 0.5–3 mm into their support,
  and grasps that load its spring links slip slowly.
- ROS-level timing is not step-exact (asynchronous command staging); exact
  reproducibility is available through the MuJoCo Python bindings.
- Object status and motor current of the Robotiq are not emulated.

## Recommendations

- Before application interfaces: define a gripper-agnostic command contract
  (normalised width, explicit grasp outcome) with client-side validation
  and deadlines, as `integration.md` motivates.
- Compare the contact behaviour (stall widths, slip, pad forces) against
  the real grippers before relying on it, and tune contact parameters or
  actuator force limits from those measurements.
- Update the cloud environment's stored setup script to match
  `scripts/setup_dev_environment.sh` (it predates the MuJoCo packages,
  `make` and `ament_cmake_ros`). Done in assignment 02, commit 22: the
  cloud environment now calls the repository's script
  (`docs/tutorials/development-environment.md`).
- Regenerate `regression_baseline.json` deliberately when MuJoCo or a model
  changes, and review the diff.

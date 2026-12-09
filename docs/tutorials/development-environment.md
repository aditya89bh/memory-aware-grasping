# Development environment

Target platform: Ubuntu 24.04, ROS 2 Jazzy, Python 3.12.

## Setup

On a fresh Ubuntu 24.04 machine or container, from the repository root:

```bash
sudo scripts/setup_dev_environment.sh
source .venv/bin/activate
source /opt/ros/jazzy/setup.bash
```

The script adds the ROS 2 apt repository, installs ROS 2 Jazzy (`ros-base`)
and the build, lint and test tooling, and creates `.venv` (Python 3.12, with
system site packages so ROS 2 Python modules are importable) with the pinned
tools from `requirements-dev.txt`. It is idempotent.

The project's cloud environment (`memory-aware-grasping`) runs this script
as its setup script (since assignment 02, commit 22):

```bash
if [ -d memory-aware-grasping ]; then
  memory-aware-grasping/scripts/setup_dev_environment.sh
fi
```

Before that, the cloud environment held its own copy of the steps, which had
fallen behind: it lacked the MuJoCo and ros2_control packages, `make`,
`ament_cmake_ros`, the EGL libraries and the package schema setup. Calling
the repository's script removes that duplication.

## Always use the virtualenv's Python

ROS 2 Jazzy's Python extensions are built for Python 3.12. Some images,
including the cloud image used for this project, place a newer
`/usr/local/bin/python3` ahead of `/usr/bin/python3` on `PATH`. In such a shell
`python3 -c "import rclpy"` fails with
`ModuleNotFoundError: No module named 'rclpy._rclpy_pybind11'`, even though
ROS 2 itself is installed correctly. ROS 2 executables are unaffected because
their shebang is `/usr/bin/python3`.

Activating `.venv` puts a Python 3.12 interpreter first on `PATH`.
`scripts/check.sh` refuses to run with any other Python version.

## Fresh-environment validation record

Run on 2026-12-07 in a new cloud session on the `memory-aware-grasping`
environment (fresh container, setup script executed before the session
started), read-only:

| Check | Result |
|---|---|
| OS | Ubuntu 24.04.5 LTS |
| ROS 2 | `ros-jazzy-ros-base` 0.11.0 installed, 203 `ros-jazzy-*` packages |
| apt installation time | ~26 s (apt history 11:03:38–11:04:04), no errors in apt logs |
| `/usr/bin/python3` | 3.12 (restored by the setup script) |
| `python3` first on `PATH` | **3.13** (`/usr/local/bin/python3`) |
| `python3 -c "import rclpy"` without venv | **failed** (`rclpy._rclpy_pybind11` missing for 3.13) |
| `.venv` | present, Python 3.12.3; ruff 0.17.6, mypy 2.4.1, pytest 7.4.4, pre-commit 4.7.0 |
| `scripts/check.sh --ros` in venv | exit 0; 30 tests passed; colcon found 0 packages |
| Network: `download.ros.org`, `packages.ros.org`, `pypi.org` | HTTP 200 |

Resolution: the `PATH` issue is documented above and `scripts/check.sh` now
checks the interpreter version. No other reproducibility problems were found.

## Reproducibility (assignment 02)

What is fixed, what is checked and what is not:

| Item | How it is controlled |
|---|---|
| OS, ROS 2 distribution, Python | Ubuntu 24.04, Jazzy, 3.12: checked by the setup script and `scripts/check.sh` |
| Python tooling | pinned in `requirements-dev.txt` (ruff, mypy, pre-commit, PyYAML stubs) |
| MuJoCo | `mujoco==3.12.0` in `requirements.txt`; must equal the version vendored by `mujoco_vendor` (smoke test) |
| ROS 2 simulation and control packages | **cannot be pinned with apt**: `packages.ros.org` serves only the latest build. Their upstream versions are recorded in `dependencies.yaml` and `tests/test_dependency_smoke.py` fails when an installed version differs. Commit 22 added `control_toolbox` 4.11.1 (the PID behind the effort limit) and `control_msgs` 5.11.0 (`ParallelGripperCommand`), with the versions already installed; no version changed |
| Simulation results | regression baselines v1 (servo) and v2 (force_pid) record the MuJoCo version and fail on any change (`docs/simulation/integration.md`) |
| Fresh installation | CI installs from a plain `ubuntu:24.04` container with `scripts/setup_dev_environment.sh` on every push, in two jobs |
| Benchmark provenance | `benchmarks/gripper_parameter_response/run.py` records the code revision, uncommitted changes and versions. CI runs it with `--require-clean` |
| Conventional baseline (assignment 03B) | CI reruns `benchmarks/conventional_baseline_tuning/tune.py` (development and held-out, `--require-clean`) and `compare.py` fails the job unless the committed results are reproduced: the same selection, the same held-out profile file, and per trial the same native parameters and evaluator label (continuous measurements within tolerances) |
| Launch tests, repeated | the `gripper-control-repeat` job runs every `grasping_control` launch test (`_ros`) three times on a fresh runner, including `test_conventional_grasping_ros` (the `conventional_grasp` node end to end on both grippers) |

### Skipped tests

`colcon test-result` reports 7 skipped tests. Each skip is by design: a
launch test is parametrized over several launch configurations, and a test
case that does not apply to one configuration skips itself there with a
reason. No test is skipped for a missing dependency or a known failure.

| Test file | Test case | Configuration | Reason |
|---|---|---|---|
| `test_speed_response_ros` | `test_fingers_stop_at_the_object` | Franka, Robotiq without an object | needs the grasp object |
| `test_speed_response_ros` | `test_stroke_duration_follows_the_speed` | Franka, Robotiq with `cylinder_d50` | free motion only |
| `test_effort_ros` | `test_unapplied_effort_fails_without_motion` | Franka, Robotiq with the effort node present | needs a missing effort node |
| `test_effort_ros` | `test_effort_sets_the_pid_clamp` | Franka with the effort node absent | needs the simulation node |

### Validation record (2026-12-07)

| Check | Result |
|---|---|
| `scripts/setup_dev_environment.sh` re-run on the development container (idempotent) | exit 0 in 24 s, 0 packages newly installed or upgraded |
| The cloud environment's new setup script, run from the checkout's parent directory | exit 0 |
| Fresh installation in CI (`ubuntu:24.04`), run of commit 21 | both jobs succeeded: checks 9 min 15 s, repeated launch tests 17 min 26 s |
| Installed versions | `mujoco_ros2_control` 0.1.4, `mujoco_vendor` 0.1.2 (MuJoCo 3.12.0), `controller_manager` 4.50.0, `joint_trajectory_controller` and `parallel_gripper_controller` 4.43.1, `control_toolbox` 4.11.1, `control_msgs` 5.11.0, `ros-base` 0.11.0, Python 3.12.3 |

The new cloud setup script runs only when a session's container is built
fresh. It has been run by hand, from the directory where the environment
runs it, but not yet by the environment itself. The first new session on
`memory-aware-grasping` will show whether it works there.

### Manual steps

These are not automated:

1. **Root access.** The setup script must run as root (`sudo`).
2. **Activate the virtualenv** in every shell (`source .venv/bin/activate`),
   and source ROS 2 (`source /opt/ros/jazzy/setup.bash`) and, for launch
   files and headless tests, the workspace (`source ros2_ws/install/setup.bash`).
   The headless tests outside colcon also need the repository root on
   `PYTHONPATH`.
3. **Upstream updates.** When `tests/test_dependency_smoke.py` reports a
   version mismatch, ROS published a new build. Either re-validate (full
   check, regression baselines, benchmarks) and update `dependencies.yaml`
   in a reviewed change, or install a fixed snapshot from
   `snapshots.ros.org`. Snapshot installation is not scripted.
4. **Cloud environment.** If its setup script is ever changed in the cloud
   settings, it must still call `scripts/setup_dev_environment.sh` rather
   than copy its steps. Its allowed hosts (`packages.ros.org`,
   `download.ros.org`, `raw.githubusercontent.com`, `github.com`, plus
   package registries) are what the script needs.

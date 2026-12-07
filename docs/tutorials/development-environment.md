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

The project's cloud environment (`memory-aware-grasping`) runs the same
installation steps as its setup script. The two must be kept in sync; the
copy in this repository is the reference.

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

# 0002: Simulation dependency selection

- Status: proposed
- Date: 2026-12-07

## Context

The simulation foundation needs MuJoCo driven through ros2_control on ROS 2
Jazzy, plus MuJoCo Python bindings for headless model validation, contact
tests and rendering. Two MuJoCo builds are involved:

1. the C++ library that `mujoco_ros2_control` links against, which runs the
   simulation behind the ROS 2 interfaces; and
2. the Python bindings used by repository tooling and tests.

If these differ, a model validated in Python may compile or behave
differently inside the ROS 2 simulation.

## Investigation (2026-12-07, Ubuntu 24.04, ROS 2 Jazzy apt repository)

| Component | Observed | Evidence |
|---|---|---|
| `ros-jazzy-mujoco-ros2-control` | 0.1.4 (apt binary) | `apt-cache policy`; upstream tag `0.1.4` = commit `3067827c09ca9eeefd33b960a127d46599466752` |
| `ros-jazzy-mujoco-vendor` | 0.1.2, bundles MuJoCo **3.12.0** | package description; `mjVERSION_HEADER 3012000` in the vendored `mujoco.h`; `libmujoco.so.3.12.0` |
| `ros-jazzy-ros2-controllers` | 4.43.1 (provides `parallel_gripper_controller`, `joint_state_broadcaster`) | `dpkg -l`; upstream tag `4.43.1` = commit `bee185cbb98815116af9cfb00ff595b0b800e91a` |
| Python | 3.12.3 (Ubuntu system interpreter used by Jazzy) | `python3 --version` |
| PyPI `mujoco` | 3.12.0 available for CPython 3.12; latest is 4.1.0 | `pip index versions mujoco` |
| numpy | 1.26.4 (Ubuntu `python3-numpy`, shared with ROS 2) | `python -c "import numpy"` in the dev virtualenv |
| MuJoCo Menagerie | `main` at `526cc497b73413ecd990200b926be9357c6e6b26` (2026-12-03) | `git rev-parse HEAD` |
| Menagerie `franka_emika_panda` | requires MuJoCo >= 2.3.3 | model README |
| Menagerie `robotiq_2f85` | requires MuJoCo >= 2.2.2 | model README |

Installing PyPI `mujoco==3.12.0` into the Python 3.12 dev virtualenv gave
`mujoco.mj_version() == 3012000`, identical to the vendored C++ library.

The upstream demo `mujoco_ros2_control_demos/01_basic_robot.launch.py
headless:=true` started in this container, activated its controllers and
published `/joint_states`. GLFW initialisation failed (no display) and the
node fell back to EGL as designed.

### Conflict found

`mujoco_ros2_control` 0.1.4 ships a `requirements.txt` for its URDF-to-MJCF
conversion scripts that pins Python `mujoco==3.6.0` (Python < 3.13). Those
bindings would not match the MuJoCo 3.12.0 engine that the same package
runs. The conversion utility is documented upstream as experimental, and this
project does not need it (the gripper models come from MuJoCo Menagerie as
MJCF), so that requirements file is **not** installed.

## Decision

Supported combination:

| Layer | Selection |
|---|---|
| OS / ROS | Ubuntu 24.04, ROS 2 Jazzy (apt) |
| ROS 2 MuJoCo integration | `ros-jazzy-mujoco-ros2-control` 0.1.4 from apt (no source build) |
| MuJoCo C++ | 3.12.0 via `ros-jazzy-mujoco-vendor` 0.1.2 |
| MuJoCo Python | `mujoco==3.12.0` from PyPI, matching the C++ library exactly |
| Controllers | `ros-jazzy-ros2-controllers` 4.43.1 from apt |
| Models | MuJoCo Menagerie at a pinned commit, vendored per model |

Rules:

- The Python bindings version must equal the vendored C++ MuJoCo version.
  A smoke test enforces this, so an apt upgrade of `mujoco_vendor` fails
  loudly instead of silently diverging.
- `mujoco_ros2_control`'s own Python `requirements.txt` is not installed.
- No dependency is patched or downgraded. If a future apt update changes the
  vendored MuJoCo version, the Python pin is updated deliberately in a
  reviewed change.

Not supported: PyPI `mujoco` 4.x together with the 3.12.0 vendor library;
building `mujoco_ros2_control` from source.

## Consequences

- apt packages from the ROS repository are not version-locked by apt itself;
  the exact versions in use are recorded and checked by the smoke tests.
- Upgrading MuJoCo requires a matching `mujoco_vendor` release on the ROS
  build farm.

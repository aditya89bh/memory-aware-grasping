# 0003: Simulation architecture

- Status: proposed
- Date: 2026-12-07

## Context

The research documents (`research/p02` on `research/p02-a`) require MuJoCo
as an actuated ROS 2 backend driven through ros2_control, reuse of existing
gripper models and standard controllers, and a strict separation between
what a controller may observe and simulator-only ground truth. Final
application interfaces are out of scope for this phase.

## Decisions

### Package

`ros2_ws/src/grasping_simulation` (ament_cmake with a Python module) holds
everything the simulation needs at run time, installed to its share
directory:

| Path | Content |
|---|---|
| `mjcf/world.xml` | shared world: physics options, floor, lights, cameras |
| `mjcf/fixtures/` | non-gripper fixtures used to test the backend |
| `urdf/` | robot descriptions (xacro) with the ros2_control hardware block |
| `config/` | controller_manager and controller configuration |
| `grasping_simulation/` | Python: headless execution and test helpers |

MJCF and URDF live inside the ROS package rather than in the top-level
`simulation/` directory so they are installed and resolvable with
`$(find grasping_simulation)`; `simulation/` keeps experiment
configurations.

### ros2_control backend

- The MuJoCo model is the source of physics; the URDF describes kinematics
  for TF and declares the ros2_control interfaces. Joint names in the
  ros2_control block must equal MuJoCo joint names.
- `mujoco_ros2_control` 0.1.4 writes a ROS `position` command directly to
  `ctrl` only for MuJoCo *position-type* actuators (affine bias with
  `biasprm[1] != 0`). The actuator's `ctrl` must therefore be expressed in
  joint units (m or rad). Tendon-driven actuators are mapped to the joint
  that has the actuator's name.
- Speed and effort command interfaces are not supported on position
  actuators by this hardware interface (the upstream code logs an error and
  skips them).
- MJCF cameras are not auto-registered as ROS image publishers
  (`auto_register_cameras=false`): they exist for offline rendering, and an
  image stream is not part of the controller's observation space.
- The ROS clock is driven by the simulation (`/clock`, `use_sim_time`).

### Headless execution

- In ROS, `mujoco_ros2_control`'s `headless` hardware parameter disables the
  viewer; rendering falls back to EGL when no display exists.
- Outside ROS, `grasping_simulation.headless.HeadlessSimulation` loads the
  same MJCF with the matching MuJoCo Python bindings for model validation,
  contact experiments and rendering. Offscreen rendering requires
  `MUJOCO_GL=egl` when no display is available.

## Consequences

- Gripper models whose actuators use other control ranges (MuJoCo Menagerie
  uses 0–255) need a documented actuator adaptation before they can be
  commanded in joint units through ros2_control.
- The simulated command interface may differ from the real vendor driver
  interface; adapters must preserve the application contract defined by the
  architecture work.

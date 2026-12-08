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
| `mjcf/objects/` | shared grasp test objects (see `docs/simulation/grasp-objects.md`) |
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

### Joint-state feedback

The ros2_control state interfaces exported by the simulation and the topics
the joint state broadcaster publishes are limited to signals with a real
hardware counterpart:

| Signal | Simulation source | Exported | Reason |
|---|---|---|---|
| joint position | MuJoCo `qpos` | yes, `/joint_states` | measured by both real grippers |
| joint velocity | MuJoCo `qvel` | state interface only where a standard controller requires it; NaN on `/joint_states` | neither real driver measures it (both publish zero placeholders) |
| joint effort | MuJoCo `qfrc_actuator` | no | simulator-only quantity; not a measured force or current |

- `joint_state_broadcaster` is configured with both `joints` and
  `interfaces: [position]`. Only then does the filter apply; unused
  `velocity`/`effort` fields are published as NaN, the broadcaster's
  "uninitialised" marker, instead of zeros. `/dynamic_joint_states` then
  carries only `position`.
- Header stamps come from the simulation clock; the publication rate equals
  the controller_manager update rate (100 Hz, simulation time).
- `mujoco_ros2_control` additionally publishes the MuJoCo actuator states
  and forces. They are simulator ground truth, not a controller observation,
  and are remapped to the evaluator namespace (below).

### Evaluator ground truth

Simulator-only quantities are published under `/evaluator` and nowhere
else, so that what a controller may observe (`/joint_states`, the gripper
action, TF) stays separate from what an evaluator may use to score a trial:

| Topic | Type | Content | Source |
|---|---|---|---|
| `/evaluator/object_odometry` | `nav_msgs/Odometry` | pose and twist of the grasp test object's free joint (`object_joint`), in the MuJoCo world frame; only when the scene has an object | upstream floating-base odometry (`odom_free_joint_name`, `odom_topic` hardware parameters) |
| `/evaluator/mujoco_actuators_states` | `sensor_msgs/JointState` | per ros2_control joint: MuJoCo position, velocity and actuator force | upstream `/mujoco_actuators_states`, remapped by the launch file |

- Upstream fixes `header.frame_id` of the odometry to `odom`; the values are
  in the MuJoCo world frame, which coincides with the URDF `world` frame.
- Neither topic is a ros2_control interface, so no controller can claim it;
  the hardware exports only the gripper joint interfaces.
- Contact forces between the object and the gripper are not published; the
  evaluator computes them offline with `grasping_simulation.contacts` and the
  MuJoCo Python bindings.
- Convention: nodes under test must not subscribe to `/evaluator/*`. This is
  a namespace convention checked by `test/test_evaluator_ground_truth.py`
  (no node subscribes in the simulation launch), not an access control: any
  ROS 2 node on the same domain could still subscribe. The policy-visible
  set and the checks of the gripper control stack are in
  [evaluator-separation.md](../simulation/evaluator-separation.md)
  (declared in `grasping_simulation/observations.py`).

### Headless execution

- In ROS, `mujoco_ros2_control`'s `headless` hardware parameter disables the
  viewer; rendering falls back to EGL when no display exists.
- Outside ROS, `grasping_simulation.headless.HeadlessSimulation` loads the
  same MJCF with the matching MuJoCo Python bindings for model validation,
  contact experiments and rendering. Offscreen rendering requires
  `MUJOCO_GL=egl` when no display is available.

### Lifecycle, stepping and determinism

Verified by `test/test_simulation_lifecycle.py` and
`test/test_launch_failures.py` (mujoco_ros2_control 0.1.4):

- Services on `/mujoco_ros2_control_node`: `set_pause`, `step_simulation`
  (only while paused, `steps > 0`) and `reset_world` (initial state or a named
  MJCF keyframe; an unknown keyframe is rejected). The reset preserves
  simulation time, so `/clock` stays monotonic.
- `/clock` is published by the physics thread with a realtime publisher that
  drops a message while the previous one is in flight; while paused it is
  published only when a step runs. Tests read exact times from single steps.
- The controller manager can skip update cycles when the host is loaded
  (overrun handling), so `/joint_states` intervals are at least, and usually
  exactly, one update period.
- Physics runs in its own thread. The controller manager samples state and
  stages commands asynchronously, so the instant at which a changed command
  takes effect, and the instants published on `/joint_states`, are not tied to
  physics steps. Header stamps are not reliable to the single physics step
  when stepping faster than real time.
- Physics itself is deterministic: after a reset to a keyframe and with a
  constant command, every position published through ROS is bit-identical to
  the reference trajectory computed with the MuJoCo Python bindings on the
  same MJCF, in order, across replays. Experiments that require reproducible
  ROS-level timing must hold commands constant across a stepping window or run
  the physics directly (`HeadlessSimulation`).
- When the hardware cannot initialise (for example a missing MJCF file), the
  `mujoco_ros2_control` node logs a fatal error but keeps running; the launch
  file therefore shuts down when the controller spawner fails. `ros2 launch`
  exits with code 0 after such a shutdown, and the simulation node aborts
  (SIGABRT) while shutting down after the failed initialisation; both are
  upstream behaviours.

## Consequences

- Gripper models whose actuators use other control ranges (MuJoCo Menagerie
  uses 0–255) need a documented actuator adaptation before they can be
  commanded in joint units through ros2_control.
- The simulated command interface may differ from the real vendor driver
  interface; adapters must preserve the application contract defined by the
  architecture work.

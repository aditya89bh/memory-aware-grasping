# Simulated Franka hand

Status of the simulated Franka Emika Panda hand used by the simulation
foundation. Every statement below is backed by a test named in the section;
capabilities that were not verified are listed as such.

## Model

- Source: MuJoCo Menagerie `franka_emika_panda/hand.xml` at
  `526cc497b73413ecd990200b926be9357c6e6b26`, vendored unmodified with its
  Apache-2.0 licence (`mjcf/third_party/menagerie/franka_emika_panda/`,
  checksums in `PROVENANCE.md`).
- Scene: `mjcf/franka_hand/scene.xml` mounts the hand, fingers down, 0.25 m
  above the floor of the shared world. The hand is fixed; no arm is simulated.

## Model mechanics (unmodified model)

Measured with the MuJoCo 3.12.0 Python bindings, timestep 0.002 s
(`test/test_franka_hand_model.py`):

| Property | Value |
|---|---|
| Joints | `finger_joint1`, `finger_joint2`: slide, 0 … 0.04 m each (total width 0 … 0.08 m) |
| Coupling | joint equality constraint; finger asymmetry < 1e-6 m during full strokes |
| Actuator | `actuator8`: position servo on tendon `split` (mean finger position), ctrl 0 … 255 mapped linearly to 0 … 0.04 m per finger (steady-state error < 1e-6 m) |
| Servo gains | kp = 100 N/m, kv = 10 N·s/m on the tendon; forcerange ±100 N |
| Full stroke time | 0.468 s to cover 99 % of the stroke, closing and opening |
| Peak finger speed | 0.26 m/s per finger; the model has no speed limit or speed input |
| Maximum actuator force | 4 N on the tendon (2 N per finger), at the largest possible position error (0.04 m); forcerange is never reached |
| Stability | five alternating 1 s open/close cycles without divergence |

### Consequences for grasping experiments

- Grip force is produced by a position servo and is proportional to the
  position error: an object holding the fingers at width *w* with a closing
  command (target 0) receives `kp · w / 2` on the tendon, i.e. at most 2 N per
  finger. The real hand accepts a commanded grasp force in newtons
  (`Grasp.action`); the simulated model has no force input. Force-dependent
  behaviour of the real hand is therefore **not** reproduced.
- Closing speed is fixed by the servo dynamics; the real hand's commanded
  speed has no simulated counterpart.

## ROS 2 description

`ros2 launch grasping_simulation simulation.launch.py system:=franka_hand`
(`test/test_franka_hand_description.py`, `test/test_franka_hand_ros.py`):

- MJCF for ros2_control: `mjcf/franka_hand/ros2_control_scene.xml` with
  `hand_ros2_control.xml`, a copy of the Menagerie hand whose only changes are
  `meshdir` and the actuator. The actuator is expressed in metres per finger
  (position actuator `finger_joint1`, ctrl 0 … 0.04, kp 100, kv 10, same
  tendon and forcerange) so that `mujoco_ros2_control` writes ROS position
  commands directly to it. The motion is identical to the upstream actuator
  within 1e-12 m. A test rejects any other difference from the vendored file.
- URDF: `urdf/franka_hand.urdf.xacro`. The hand is fixed to `world` at the
  scene's mount pose; `finger_joint1` and `finger_joint2` are prismatic,
  0 … 0.04 m, with `finger_joint2` a URDF mimic of `finger_joint1`. TF frames
  `hand`, `left_finger` and `right_finger` agree with MuJoCo body poses
  (< 1e-9 m from the URDF, < 1e-4 m on `/tf`). Inertial values are the
  Menagerie values; no visual meshes are included (rendering uses MuJoCo).
  Joint names are the MuJoCo names; `franka_description` uses a `panda_`
  prefix.
- ros2_control interfaces:

  | Joint | Command | State |
  |---|---|---|
  | `finger_joint1` | position (m per finger, 0 … 0.04) | position; velocity (simulator-only, for `parallel_gripper_controller` stall detection) |
  | `finger_joint2` | none (mimic of `finger_joint1`) | position, read from its own MuJoCo joint |

  The hardware interface logs a warning that no actuator named
  `finger_joint2` exists; that is expected for a mimic joint.
- `/joint_states` (100 Hz, `frame_id: hand`) carries the positions of both
  fingers (half the total opening width each, as on the real hand);
  velocity and effort are NaN.

## Gripper control

`gripper_controller` is the standard `parallel_gripper_controller`
(`parallel_gripper_action_controller/GripperActionController`, ros2_controllers
4.43.1) on `finger_joint1`; no custom controller is used.

- Action: `/gripper_controller/gripper_cmd`
  (`control_msgs/action/ParallelGripperCommand`). The goal is one position in
  metres **per finger** (0 closed … 0.04 open; total width is twice the
  value). The real `franka_gripper` actions (`Grasp`, `Move`) use total width;
  an adapter must convert.
- `goal_tolerance` 0.002 m. `allow_stalling: true`: when the fingers stop
  before the goal (for example on an object) for `stall_timeout` (1 s), the
  action succeeds with `stalled=true`, `reached_goal=false`. The action status
  is therefore a command result, not a grasp outcome.
- Verified: open (0.04), close (0.0) and half-open (0.02) goals succeed with
  `reached_goal=true`, and both measured finger positions reach the target
  within 0.002 m (`test/test_franka_hand_ros.py`).

## Command response

`test/test_franka_command_response.py`, simulation time, controller at
100 Hz (values from one run on 2026-12-07; the tests assert ranges):

| Behaviour | Result |
|---|---|
| Position goals 0, 0.005, 0.01, 0.02, 0.03, 0.035, 0.04 m | all `SUCCEEDED`, `reached_goal=true`; settled finger positions within 1e-4 m of the goal (both fingers) |
| Result timing | the goal succeeds as soon as the finger is within `goal_tolerance` (2 mm), while it is still moving: `result.state.position` is that instantaneous position (e.g. 0.0381 for goal 0.04), not the settled position |
| Full stroke, motion onset to within 2 mm | closing 0.310–0.312 s, opening 0.310–0.312 s (three runs) |
| Goal `velocity` (0.005 vs 0.2 m/s) and `effort` (1 vs 100) | **no effect**: closing 0.310–0.312 s in all cases, equal within the 2 ms physics step |
| Goal outside 0 … 0.04 (0.06, −0.01) | accepted and forwarded unchanged; MuJoCo clamps the actuator to its range, the fingers stop at the limit, and after `stall_timeout` the goal `SUCCEEDED` with `stalled=true`, `reached_goal=false` |
| Goal with 0 or 2 positions | rejected |
| New goal while one is active | the active goal is `CANCELED`; the new goal executes |
| `result.state.effort` | always 0.0: `parallel_gripper_controller` 4.43.1 never assigns the value it reports there. It is neither a force nor a current and must not be used |

### Unsupported capabilities (simulation)

| Real-hand capability | Simulation |
|---|---|
| Commanded speed (`Move`/`Grasp` speed, m/s) | unavailable: ignored; speed fixed by servo dynamics (peak 0.26 m/s per finger) |
| Commanded grasp force (`Grasp` force, N) | unavailable: ignored; force is position-error dependent, at most 2 N per finger |
| Grasp epsilon (inner/outer tolerance) | unavailable; only `goal_tolerance` |
| `Homing` | unavailable (no calibration in simulation) |
| Range check of goals | not enforced by the controller; out-of-range goals stall at the limit |

## Feedback

`test/test_franka_feedback.py`. Compared with the real hand as reviewed in
`research/p02/04-franka-hand-capability-review.md` (research branch):

| Signal | Real hand | Simulation (ROS 2) |
|---|---|---|
| Finger positions | `JointState`, half-width per finger | **available**: `/joint_states` `finger_joint1`, `finger_joint2` (m), 100 Hz simulation time; each read from its own MuJoCo joint |
| Finger velocity | zero placeholder | **unavailable**: NaN on `/joint_states`. A velocity state interface exists only for the controller's stall detection |
| Finger effort / grasp force | zero placeholder; commanded force is an input, not a measurement | **unavailable**: NaN; no effort interface exported |
| Motor current, temperature | not provided | **unavailable** |
| Grasp success (`Grasp` result) | result of a native action | **unavailable**: `ParallelGripperCommand` reports `reached_goal` / `stalled`, which are command results, not grasp outcomes |
| Action feedback during a goal | native actions publish feedback | **unavailable**: `parallel_gripper_controller` publishes none |
| `/dynamic_joint_states` | — | position only |

Exported hardware interfaces: state `finger_joint1/position`,
`finger_joint1/velocity`, `finger_joint2/position`; command
`finger_joint1/position`.

`/evaluator/mujoco_actuators_states` (actuator positions, velocities and
MuJoCo actuator forces) is published by the simulator. It is simulator ground
truth, not feedback, and is isolated for evaluator use (see "Evaluator ground truth"
in `docs/design-decisions/0003-simulation-architecture.md`).

## Rigid object contact

Verified with the shared grasp test objects (`docs/simulation/grasp-objects.md`)
by `test/test_franka_object_contact.py` (MuJoCo Python bindings, all objects)
and `test/test_franka_object_contact_ros.py` (ROS 2, `cylinder_d50`).

Closing fully (goal 0 m) on each object, measured after 1.5 s:

| Object | Finger position (each) | Normal force per finger |
|---|---|---|
| `cylinder_d30` | 14.75 mm | 0.73 N |
| `cube_40` | 19.96 mm | 1.00 N |
| `cylinder_d50` | 24.82 mm | 1.24 N |
| `cylinder_d70` | 34.86 mm | 1.75 N |

- The fingers stop symmetrically at the object (within 0.5 mm of half its
  width; the soft contact lets the pads penetrate by about 0.2 mm).
- The squeezing force is the position servo's: 100 N/m on the mean finger
  position, split equally between the fingers. Grip force therefore grows
  with object width, up to 2 N per finger, and is not set by the goal's
  effort field. Force-dependent behaviour of the real hand is not reproduced
  (see "Consequences for grasping experiments").
- The object is not pushed off centre (< 0.5 mm).
- When the pedestal is removed, friction on the two pads holds each object;
  it creeps down by about 0.1 mm in 2 s (soft contact).
- Through ROS 2, a goal inside the object (0 m or 0.02 m) ends as
  `SUCCEEDED` with `stalled: true`, `reached_goal: false` and the result
  position at the object's half width; both fingers report that position on
  `/joint_states`. A goal short of the object (0.03 m) is reached. Contact
  itself is not observable through ROS 2: a client infers it from the stall.

## Force-actuated variant (`actuation:=force_pid`)

`mjcf/franka_hand/hand_force_ros2_control.xml` replaces the position servo
with a unit-gain tendon force, keeping the upstream damping and force range.
`mujoco_ros2_control`'s PID (`config/franka_hand/pids.yaml`) closes the
position loop, and `joint_trajectory_controller` ramps the reference, which
makes the speed configurable through the gripper command gateway. The
gateway also sets the PID output clamp per goal, which makes the effort
configurable (N of tendon force shared by both fingers, 2–100, default 20;
[effort-control-design.md](effort-control-design.md)). Everything
above describes the default servo model, which is unchanged. See
[speed-control-design.md](speed-control-design.md) and
[control-hardening.md](control-hardening.md).

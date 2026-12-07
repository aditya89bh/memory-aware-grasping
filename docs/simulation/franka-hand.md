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

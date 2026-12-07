# Simulated Robotiq 2F-85

Status of the simulated Robotiq 2F-85 used by the simulation foundation.
Every statement below is backed by a test named in the section; capabilities
that were not verified are listed as such.

## Model

- Source: MuJoCo Menagerie `robotiq_2f85/2f85.xml` at
  `526cc497b73413ecd990200b926be9357c6e6b26`, vendored unmodified with its
  BSD-2-Clause licence (Copyright (c) 2013, ROS-Industrial)
  (`mjcf/third_party/menagerie/robotiq_2f85/`, checksums in `PROVENANCE.md`).
- Scene: `mjcf/robotiq_2f85/scene.xml` mounts the gripper, fingers down,
  0.3 m above the floor of the shared world (fingertip `pinch` site at
  0.144 m). The gripper is fixed; no arm is simulated.

## Model mechanics (unmodified model)

Measured with the MuJoCo 3.12.0 Python bindings, timestep 0.002 s
(`test/test_robotiq_model.py`):

| Property | Value |
|---|---|
| Linkage | per side: `driver` (actuated through the tendon), `coupler`, `spring_link`, `follower` joints; four-bar loops closed by `connect` equality constraints |
| Coupling | the two driver joints are coupled by a joint equality constraint (difference < 1e-5 rad); followers are **not** coupled across sides |
| Actuator | `fingers_actuator`: position servo on tendon `split` (mean driver angle), ctrl 0 … 255 mapped to 0 … 0.8 rad; kp 100, kv 10; forcerange ±5 |
| Steady-state offset | driver settles 0.002–0.003 rad above the target: the spring links load the servo |
| Free motion | followers counter-rotate (|follower + driver| < 0.03 rad), keeping the pads parallel; pad-centre distance 0.093 m open, decreasing monotonically while closing |
| Full close (ctrl 255) | pads meet at driver ≈ 0.781 rad (not 0.8) |
| Timing | closing to 95 % of the final driver angle in 0.268 s; opening to 1 % of the range in 0.516 s |
| Force | the tendon force saturates at the ±5 forcerange during motion |
| Adaptive behaviour | with a fixed 15 mm cylinder between the proximal links, the drivers close to 0.796 rad while the distal links leave the parallel configuration (|follower + driver| > 0.3 rad on at least one side) and settle differently on each side |
| Stability | six alternating 1 s open/close cycles without divergence |

### Consequences for grasping experiments

- The simulated fingers conform to objects (underactuated linkage), as the
  real 2F-85 does; whether contact forces match the real gripper was not
  validated.
- The actuator has no speed or force input other than its fixed gains and
  force limit. The real gripper's speed and force settings (and the
  object-detection status that depends on them) have no simulated counterpart
  in the model itself.

## ROS 2 description

`ros2 launch grasping_simulation simulation.launch.py system:=robotiq_2f85`
(`test/test_robotiq_description.py`, `test/test_robotiq_ros.py`):

- MJCF for ros2_control: `mjcf/robotiq_2f85/ros2_control_scene.xml` with
  `2f85_ros2_control.xml`, a copy of the Menagerie model whose only changes
  are `meshdir` and the actuator: a position actuator named
  `left_driver_joint`, ctrl 0 … 0.8 rad, kp 100, kv 10, same tendon and
  forcerange. Upstream rounds its gain (0.3137255), so targets differ by at
  most 3e-8 rad; trajectories agree within 1e-6 rad in free motion and within
  2e-4 rad when the pads touch at full close (contact amplifies the
  difference). A test rejects any other difference from the vendored file.
- URDF: `urdf/robotiq_2f85.urdf.xacro`. Link and joint names are the MuJoCo
  names. URDF cannot express the closed four-bar linkages, so the URDF is an
  open tree in which every joint except `left_driver_joint` is a mimic of it,
  with the free-motion relation fitted in MuJoCo (right driver ×1, spring
  links ×1, followers ×−0.96, couplers ×0; residual < 1e-3 rad). The
  follower joint axis is offset from the MuJoCo follower body frame; a
  `*_follower_pivot` link on the axis reproduces it. In free motion all
  frames agree with MuJoCo within 0.2 mm. **During contact the TF does not
  show the adaptive finger configuration**: it shows the free-motion pose for
  the measured driver angle.
- ros2_control interfaces: `left_driver_joint` only. Command: position
  (rad, 0 … 0.8). State: position, and velocity (simulator-only, for
  `parallel_gripper_controller` stall detection). The other MuJoCo joints are
  registered by the hardware interface as passive and are not exported.
- `/joint_states` (100 Hz, `frame_id: base`) carries `left_driver_joint`
  only, like the real gripper, which reports a single position; velocity and
  effort are NaN.
- Units: the real ROS 2 driver reports the knuckle angle with a different
  range (about 0 … 0.79 rad per the capability review); an adapter must map
  between them.

## Gripper control

`gripper_controller` is the standard `parallel_gripper_controller`
(`parallel_gripper_action_controller/GripperActionController`, ros2_controllers
4.43.1) on `left_driver_joint`; no custom controller is used.

- Action: `/gripper_controller/gripper_cmd`
  (`control_msgs/action/ParallelGripperCommand`). The goal is the driver angle
  in rad (0 open … 0.8 closed).
- `goal_tolerance` 0.01 rad (the spring links leave a 0.002–0.003 rad
  steady-state offset). `allow_stalling: true`: a goal the fingers cannot
  reach (an object, or the opposite pad) ends `SUCCEEDED` with
  `stalled=true`, `reached_goal=false` after `stall_timeout` (1 s) below
  `stall_velocity_threshold` (0.05 rad/s; see "Rigid object contact" for why
  it is not lower).
- Verified (`test/test_robotiq_ros.py`): goals 0.0, 0.2, 0.4, 0.75 rad
  succeed with `reached_goal=true` and the driver settles 0 … 0.005 rad
  above the goal. A 0.8 rad goal without an object stalls at 0.781 rad,
  where the pads meet.

## Command response

`test/test_robotiq_command_response.py`, simulation time, controller at
100 Hz (values from runs on 2026-12-07; the tests assert ranges):

| Behaviour | Result |
|---|---|
| Driver goals 0, 0.1, 0.2, 0.3, 0.5, 0.65, 0.75 rad | all `SUCCEEDED`, `reached_goal=true`; the driver settles 0.002–0.003 rad above the goal (spring-link load) |
| Result timing | the goal succeeds when the driver is within `goal_tolerance` (0.01 rad), while still moving: e.g. 0.7407 reported for goal 0.75, settled 0.7519 |
| 0 → 0.75 rad, motion onset to within 0.01 rad | closing 0.430–0.432 s, opening 0.480–0.484 s (the tendon force is saturated at ±5 for most of the motion) |
| Goal `velocity` (0.01 vs 10) and `effort` (0 vs 255) | **no effect**: 0.430–0.432 s in all cases |
| Goal 1.0 rad / −0.1 rad | accepted and forwarded unchanged; the driver stops where the pads meet (0.781 rad) / at its limit plus the spring offset (0.003 rad); `SUCCEEDED` with `stalled=true`, `reached_goal=false` |
| Goal with 0 or 2 positions | rejected |
| New goal while one is active | the active goal is `CANCELED`; the new goal executes |
| `result.state.effort` | always 0.0 (never assigned by `parallel_gripper_controller` 4.43.1) |

### Effort is not force

On the real 2F-85 the effort setting is a motor-current threshold, not a
measured contact force (`research/p02/03-robotiq-2f85-capability-review.md`).
In this simulation the goal effort is ignored entirely, and the MuJoCo
actuator force (`/evaluator/mujoco_actuators_states`) is simulator ground truth.
Neither may be reported as a measured grip force.

### Unsupported capabilities (simulation)

| Real-gripper capability | Simulation |
|---|---|
| Speed setting | unavailable: ignored; speed fixed by the servo and its force limit |
| Force (current threshold) setting | unavailable: ignored; fixed actuator force limit (±5 on the tendon) |
| Goal range check | not enforced by the controller; out-of-range goals stall |
| Activation / reset sequence | unavailable (no activation state in simulation) |

## Feedback

`test/test_robotiq_feedback.py`. Compared with the real gripper as reviewed
in `research/p02/03-robotiq-2f85-capability-review.md` (research branch):

| Signal | Real gripper | Simulation (ROS 2) |
|---|---|---|
| Position | knuckle angle (rad) / register 0–255 | **available**: `/joint_states` `left_driver_joint` (rad, 0 … 0.8), 100 Hz simulation time |
| Velocity | not reported | **unavailable**: NaN on `/joint_states`; a velocity state interface exists only for the controller's stall detection |
| Motor current (A) | reported (`gCU`) | **unavailable**: no motor or current model. The MuJoCo actuator force on `/evaluator/mujoco_actuators_states` is simulator ground truth; converting it to a current would fabricate a measurement |
| Object status (`gOBJ` 0–3) | reported continuously | **unavailable**: see below |
| Fault / activation status | reported | **unavailable** |
| Action feedback during a goal | — | **unavailable**: `parallel_gripper_controller` publishes none |
| `/dynamic_joint_states` | — | position only |

Exported hardware interfaces: state `left_driver_joint/position`,
`left_driver_joint/velocity`; command `left_driver_joint/position`.

### Object-status emulation (investigated, not implemented)

The only simulation signals related to object detection are the
`ParallelGripperCommand` result fields. A mapping `reached_goal` → 3
(requested position reached), `stalled` while closing → 2 (object detected
while closing), `stalled` while opening → 1 was examined and found
insufficient:

- it is available only when a goal ends, after `stall_timeout` (1 s), not
  continuously while the fingers move (status 0 cannot be reproduced from
  the result alone);
- it is ambiguous: closing fully without an object also stalls, because the
  pads meet at 0.781 rad before the 0.8 rad goal (verified by the test), so
  "stalled while closing" does not imply an object;
- the real status depends on the current threshold (effort setting), which
  the simulation does not model.

Object status is therefore marked **unavailable** in simulation. Any later
adapter that derives a status from these results must label it as an
inference, not as gripper-reported object detection.

## Rigid object contact

Verified with the shared grasp test objects (`docs/simulation/grasp-objects.md`)
by `test/test_robotiq_object_contact.py` (MuJoCo Python bindings, all objects)
and `test/test_robotiq_object_contact_ros.py` (ROS 2, `cylinder_d50`).

Closing fully (driver goal 0.8 rad) on each object, measured after 3 s:

| Object | Driver angle | Links touching the object (> 0.5 N) | Normal force per pad | Without pedestal (4 s) |
|---|---|---|---|---|
| `cylinder_d30` | 0.536 rad | pads, spring links (1.3 N) | 42.5 N | held (< 0.5 mm) |
| `cube_40` | 0.446 rad | pads | 40.6 N | held (< 0.5 mm) |
| `cylinder_d50` | 0.340 rad | pads, spring links (4.4 N) | 35.7 N | slips 2.4 mm |
| `cylinder_d70` | 0.149 rad | pads, spring links (19.9 N) | 33.5 N | slips 3.3 mm |

- The actuator saturates at its 5 N force limit while squeezing; the linkage
  multiplies that to 33–43 N normal force per pad. Both sides are symmetric
  (within 1 %) and the object is not pushed sideways (< 0.5 mm).
- Wider objects stop the linkage at smaller driver angles. On the 30 mm
  cylinder and the cube the pads stay parallel; on the 70 mm cylinder the
  spring links reach the object first and the fingers wrap around it
  (follower −0.05 rad at driver 0.15 rad), the adaptive behaviour of the
  underactuated linkage.
- The closing pads push the object down: its pedestal carries 20–39 N and
  yields by 0.5–3 mm (soft contact). A grasp on a support is therefore not
  load-free for the support in this model.
- Without the pedestal, the pad-only grasps hold. The grasps that also load
  the spring links (`cylinder_d50`, `cylinder_d70`) keep the object but let it
  slip slowly (0.2–0.3 mm/s), and for `cylinder_d50` the driver keeps
  chattering at up to 0.025 rad/s and creeps (0.340 → 0.351 rad over 12 s).
  This is a property of the simulated contact; it has not been compared with
  the real gripper.
- Because of that chatter, `stall_velocity_threshold` is 0.05 rad/s; with the
  earlier 0.001 rad/s a goal on `cylinder_d50` never finished.
- Through ROS 2, goals inside the object (0.8 rad, 0.6 rad) end as
  `SUCCEEDED` with `stalled: true`, `reached_goal: false` and the result
  position at 0.34 rad; a goal short of the object (0.25 rad) is reached.
  Contact is not observable through ROS 2 beyond this stall.

## Force-actuated variant (`actuation:=force_pid`)

`mjcf/robotiq_2f85/2f85_force_ros2_control.xml` replaces the position servo
with a unit-gain tendon torque (N·m on tendon `split`). It keeps the upstream
force range (±5 N·m) and reduces the velocity damping from 10 to
2 N·m·s/rad, so that low effort limits can still move the fingers.
`mujoco_ros2_control`'s PID (`config/robotiq_2f85/pids.yaml`) closes the
position loop, and `joint_trajectory_controller`
(`config/robotiq_2f85/controllers_force_pid.yaml`) ramps the reference. This
makes the speed (rad/s of the driver joint, 0.1–1.5, default 1.0)
configurable through the gripper command gateway, which uses this variant by
default. The gateway also sets the PID output clamp per goal: the effort
limit, in N·m of driver tendon torque (0.5–5, default 5). This is not a pad
force and not the real gripper's force setting, which limits motor current;
the simulation has no motor current
([effort-control-design.md](effort-control-design.md)). Everything above describes the default servo model of
`grasping_simulation`'s launch, which is unchanged. See
[speed-control-design.md](speed-control-design.md) and
[control-hardening.md](control-hardening.md).

# Configurable gripper speed: design

Status: design for WP-C (commits 09–11). Implemented for the Franka hand in
commit 09. Changes made during implementation: the PI gains were retuned
(p = 500, i = 1000) after the prototype gains (100, 2000) settled too slowly
in ROS. They had about 0.8 s of oscillatory settling; the headless replica
(`grasping_simulation.force_control`) was used for the tuning. Implemented
for the Robotiq 2F-85 in commit 10, with one further change: its actuator
damping is 2 instead of the upstream 10 N·m·s/rad (see Coupling below);
PI gains p = 150, i = 300. Commit 13 raised the Franka integral gain to
3000 so that grasp force builds up quickly (effort-control-design.md); the
Franka measurements in the Validation section were taken with i = 1000, and
the speed tests pass with both. Measurements marked *prototype*
come from a throw-away ROS 2 prototype; the implementation re-measures them
(`docs/simulation/control-hardening.md`).

## What "speed" means here

A gripper command may carry a speed limit (`ParallelGripperCommand`
`command.velocity[0]`). It is the largest rate at which the **commanded
position of the actuated joint** may change, in the gripper's native joint
units:

| Gripper | Actuated joint | Speed unit | Relation to the real device |
|---|---|---|---|
| Franka hand | `finger_joint1`, one finger, m | m/s **per finger** | `franka_gripper` Move/Grasp take a speed for the **total aperture** (width = 2 × finger position). An adapter must convert: aperture speed = 2 × finger speed. Not done here. |
| Robotiq 2F-85 | `left_driver_joint`, knuckle angle, rad | rad/s of the driver joint | The real speed setting is a register (0–255) without a calibrated mapping to rad/s. No mapping is claimed. |

The speed is a limit on the reference, not a guarantee of the measured
finger speed. The fingers lag the reference, stop at an object, and can be
slowed by the effort limit (see Coupling below). A command without a speed
uses the gripper's configured default speed.

## Why the current simulation cannot do it

- The derived models use a MuJoCo **position servo** (`kp` 100, `kv` 10).
  The servo pulls toward the target as fast as its gains and force range
  allow: a fixed peak of 0.26 m/s per finger (Franka), with no speed input.
- `parallel_gripper_controller` 4.43.1 can forward a goal's speed to a
  `max_velocity_interface`, but `mujoco_ros2_control` 0.1.4 has no command
  interface that limits a position servo's speed. Goal speeds are therefore
  ignored today (documented in `franka-hand.md` and `robotiq-2f85.md`).

## Options considered

| Option | Verdict |
|---|---|
| A. Ramp the position reference with `joint_trajectory_controller` (JTC); actuate through a MuJoCo force actuator closed by `mujoco_ros2_control`'s position PID | **chosen**: standard ROS 2 controllers, no upstream changes, speed set per goal |
| B. Gateway streams interpolated setpoints to `parallel_gripper_controller` | rejected: re-sends a goal every cycle, preempts its own goals and depends on the gateway's own timing |
| C. Change the servo gains per goal to make it slower | rejected: changes stiffness and grasp force, not speed; not a speed limit |
| D. Patch `mujoco_ros2_control` or the controllers | excluded: vendored and upstream packages stay unmodified |
| E. MuJoCo velocity actuator with an outer position loop | rejected: duplicates option A with a less standard controller |

## Chosen design

1. **Models.** New derived MJCF files sit next to the existing ones, which
   stay unchanged: `hand_force_ros2_control.xml` and
   `2f85_force_ros2_control.xml`, each with its own `*_force_scene.xml`. The
   only change from the existing derived models is the actuator. A `general`
   actuator with unit gain (ctrl is the tendon force, or torque for the
   Robotiq) keeps the upstream velocity damping (`biasprm 0 0 -10`), so the
   passive behaviour matches the servo. Exception, found during
   implementation: the Robotiq uses `biasprm 0 0 -2` (see Coupling below). The existing models, their
   regression baseline and every existing test keep using the position servo.
2. **Hardware PID.** `mujoco_ros2_control` closes the position loop on the
   actuated joint with `control_toolbox` PID gains from a `pids_config_file`
   (`pid_gains.position.<joint>`), at the controller-manager rate (100 Hz).
   It uses a PI controller with conditional-integration anti-windup: without
   the integral term the servo stalls short of the target under load.
3. **Reference ramp.** `joint_trajectory_controller` replaces
   `parallel_gripper_controller` in this configuration. Path and goal
   tolerances are disabled (0), so a finger blocked by an object does not
   abort the trajectory.
4. **Gateway backend.** For each accepted goal, the gateway sends a one-point
   trajectory from the measured position to the target, with duration
   |target − position| / speed. When the trajectory ends, it waits for the
   finger to settle. The goal is *reached* when the joint is within the
   configured tolerance of the target. It is *stalled* when the joint speed
   stays below a threshold for the stall timeout. These are the same result
   fields (`reached_goal`, `stalled`) and semantics as
   `parallel_gripper_controller`. Readiness, deadlines, cancellation and
   outcomes stay as they are. Cancellation cancels the trajectory, and JTC
   then holds the current position.
5. **Selection.** `grasping_simulation`'s launch gets an `actuation` argument:
   `servo` (default, existing behaviour) or `force_pid` (new).
   `grasping_control`'s launch uses `force_pid`, and the gateway is
   configured with the matching backend.
6. **Limits.** `config/grippers.yaml` marks speed as supported, with a range
   and a default, once the backend for that gripper is in place. Speeds
   outside the range are rejected, not clipped.

## Coupling with effort

The actuator's velocity damping acts inside the same force budget as the
effort limit (WP-D). In free motion the finger cannot go faster than about
effort / damping in joint units.

- Franka hand: damping 10 N·s/m (upstream). At 2 N, about 0.2 m/s per
  finger, above the configured maximum of 0.1 m/s.
- Robotiq 2F-85: with the upstream 10 N·m·s/rad inside its ±5 N·m force
  range, the headless loop (`grasping_simulation.force_control`) could not
  reach 0.5 rad/s even at 2 N·m, and at 0.5 N·m it did not close the
  fingers at all. The force model therefore uses 2 N·m·s/rad. Measured in
  the headless loop, effort 5 N·m: 90 % of a 0.75 rad close at 0.2, 1.0 and
  1.5 rad/s took 3.37, 0.67 and 0.45 s (ideal 3.38, 0.68, 0.45 s), with a
  tracking lag of at most 0.02 rad. At 2 N·m speeds up to 1.0 rad/s were
  tracked; at 0.5 N·m the motion was effort-limited above about 0.2 rad/s.
  The servo model keeps the upstream damping; the two variants are not
  dynamically identical.

The configured speed ranges are chosen so that the default effort does not
limit them. Low efforts combined with high speeds are effort-limited, and
the benchmarks report this.

## Prototype measurements (Franka hand, ROS 2)

The *prototype*: a JTC ramp from 0.04 to 0 m (full close), PID p = 100,
i = 2000, output clamp ±20 N.

| Speed limit | 90 % rise time measured | ideal (0.9 × 0.04 m / speed) |
|---|---|---|
| 0.02 m/s | 1.74 s | 1.80 s |
| 0.05 m/s | 0.64 s | 0.72 s |
| 0.2 m/s | 0.17 s | 0.18 s |

Setting the PID output clamp at run time (`u_clamp_max/min` on
`/mujoco_ros2_control_node`) took effect immediately. An unramped step
closed in 0.25 s at ±2 N and 0.09 s at ±20 N. This is the effort mechanism
for WP-D.

## Validation (commit 11)

Two tests measure the response on both grippers at three speeds each.

**Headless** (`grasping_simulation/test/test_speed_response.py`, the
replica of the loop, deterministic). Durations run from the start of the
ramp to 90 % of the stroke (Franka 0.04 ↔ 0 m per finger; Robotiq 0 ↔
0.75 rad). Tracking is the largest |reference − position| during the ramp.
First contact with `cylinder_d50` comes from simulator contacts (ground
truth, used only by the test):

| Gripper | Speed | Close 90 % (s) | Open 90 % (s) | Ideal (s) | Tracking error | First contact (s) | Position at contact |
|---|---|---|---|---|---|---|---|
| Franka hand | 0.01 m/s | 3.60 | 3.60 | 3.60 | 0.2 mm | 1.52 | 24.8 mm |
| Franka hand | 0.05 m/s | 0.72 | 0.73 | 0.72 | 1.0 mm | 0.32 | 24.7 mm |
| Franka hand | 0.1 m/s | 0.37 | 0.37 | 0.36 | 2.1 mm | 0.18 | 24.2 mm |
| Robotiq 2F-85 | 0.2 rad/s | 3.37 | 3.37 | 3.38 | 0.002 rad | 1.41 | 0.282 rad |
| Robotiq 2F-85 | 1.0 rad/s | 0.67 | 0.68 | 0.68 | 0.007 rad | 0.30 | 0.291 rad |
| Robotiq 2F-85 | 1.5 rad/s | 0.45 | 0.45 | 0.45 | 0.010 rad | 0.20 | 0.285 rad |

The test also checks that the displacement at a quarter, half and three
quarters of the ramp is speed × time within 3 % of the stroke, and that the
contact time equals the travel to the object divided by the speed, within
the tracking lag plus 0.02 s.

**ROS 2** (`grasping_control/test/test_speed_response_ros.py`). Goals go
through `/gripper/command` with a speed, and the response is read from
`/joint_states` (simulation-time stamps) only. Durations run from motion
onset (1 % of the stroke) to 90 %. One run on the development container:

| Gripper | Speed | Close 90 % (s) | Open 90 % (s) | Ideal (s) | Stop on `cylinder_d50` after (s) | Travel / speed (s) |
|---|---|---|---|---|---|---|
| Franka hand | 0.02 m/s | 1.746 | 1.702 | 1.800 | 0.682 | 0.775 |
| Franka hand | 0.05 m/s | 0.680 | 0.674 | 0.720 | 0.292 | 0.310 |
| Franka hand | 0.1 m/s | 0.340 | 0.340 | 0.360 | 0.260 | 0.155 |
| Robotiq 2F-85 | 0.2 rad/s | 3.320 | 3.316 | 3.375 | 1.706 | 1.748 |
| Robotiq 2F-85 | 0.8 rad/s | 0.810 | 0.820 | 0.844 | 0.432 | 0.436 |
| Robotiq 2F-85 | 1.5 rad/s | 0.430 | 0.440 | 0.450 | 0.210 | 0.233 |

The fingers stopped at the same position at every speed: Franka 24.5 mm
per finger, Robotiq 0.349–0.350 rad. Measured durations are slightly below
the ideal because onset is taken at 1 % of the stroke. "Stopped" is the
first sample within 2 % of the stroke of the final position. On the Franka
at 0.1 m/s the fingers reached that band after 0.26 s in this run and after
0.17 s in the next, later than the travel predicts (0.155 s). The cause,
for example a brief rebound at impact, was not investigated. The test accepts 0.15 s + 15 %;
timing in ROS depends on the host's load.

## Limitations

- Speeds are simulation behaviour, not calibrated against hardware.
- In the headless loop, closing the Franka force model at 1 m/s (ten
  times the configured maximum) locks the fingers in each other's
  collision geometry. Speeds within the configured range do not, but the
  `follow_joint_trajectory` bypass (`control-hardening.md`) does not
  enforce the range.
- The Robotiq force model's damping differs from the upstream model; its
  free-motion dynamics differ from the servo model's.
- The PID gains are tuned for the simulated mechanism and give no
  information about the real controllers.
- The ramp runs in simulation time; deadlines stay on the wall clock
  (`control-hardening.md`).
- The speed limit bounds the **reference**, not the finger. The finger lags
  the reference at the start of a motion and catches up later, so over part
  of the stroke it moves faster than the limit. Averaged from 10 % to 90 %
  of the stroke, in the headless replica: Franka +2 to +7 % at 0.02–0.05 m/s,
  and +7 % (closing) and +14 % (opening) at 0.1 m/s; Robotiq +0.3 to +3 %.
  In CI, through ROS 2, the Franka opening at 0.1 m/s measured +16 %. This
  was found by the repeated launch-test job (commit 21) and the test bound
  set to −15 % / +25 %. A limit that also bounds the finger's own speed
  would need a velocity limit in the loop, which is not implemented.

# Configurable gripper effort: design

Status: design for WP-D (commits 13–15). Implemented for the Franka hand in
commit 13 (gateway mechanism, limits, integral gain 3000) and for the
Robotiq 2F-85 in commit 14 (limits in N·m; no gain change). It builds on the force-actuated
models and the `trajectory` backend of the speed design
([speed-control-design.md](speed-control-design.md)). Headless measurements
come from the replica of the position loop
(`grasping_simulation.force_control`). ROS 2 measurements follow in the
implementation commits.

## Three quantities, kept apart

| Quantity | What it is here | Who sees it |
|---|---|---|
| **Actuator effort limit** | The command's `effort[0]`: the largest force the simulated actuator may apply on its tendon. Franka hand: N on tendon `split`, shared equally by the two fingers. Robotiq 2F-85: N·m on tendon `split` of the two driver joints. It bounds the output of the position PID. | the client (it is part of the command) |
| **Requested grasp force** | A force at the fingertips that a client wants to achieve. **Not provided.** `ParallelGripperCommand` has no such field. The gateway does not convert one into the other, and no calibration exists. | — |
| **Simulated contact force** | The normal force MuJoCo computes between the pads and the object. It follows from the effort limit, the geometry and, for the Robotiq, the linkage. | evaluation only (simulator ground truth) |

What the actuator actually applies at a given moment (≤ the limit) is
simulator state. It is published only under `/evaluator`
(`/evaluator/mujoco_actuators_states`, as the actuated joint's share: half
the actuator force, see Validation). The gateway's result keeps its
`effort` field empty, as before, because no effort is measured on the
policy path.

### Relation to the real devices (not claimed)

- **Franka hand.** `franka_gripper`'s Grasp action takes a grasp force in N
  for the two fingers. Here, in static contact, each finger presses with
  about effort / 2 (measured below). This is a property of the simulated
  tendon, not a calibration against the real hand. No equivalence is
  claimed.
- **Robotiq 2F-85.** The real force setting is a register (0–255) that sets
  a motor current threshold. The simulation has no motor and no current,
  and none is invented. The effort limit is an actuator torque on the
  simulated linkage. The pad force it produces depends on the finger
  configuration (measured below). The real force register cannot be mapped
  to it.

## Mechanism

The PID output clamp (`u_clamp_max` / `u_clamp_min` of
`pid_gains.position.<joint>` on `/mujoco_ros2_control_node`) is the effort
limit. The speed prototype showed that setting it at run time takes effect
immediately (speed-control-design.md, Prototype measurements). The actuator
force range bounds it in any case (Franka ±100 N, Robotiq ±5 N·m).

For each accepted goal, before it sends the trajectory, the gateway:

1. takes the command's effort, or the gripper's default effort if the
   command has none;
2. sets `u_clamp_max = effort` and `u_clamp_min = -effort` with one
   `SetParameters` call, bounded by `acceptance_timeout`;
3. if the call fails or a parameter is refused, ends the goal as
   `execution_failed` with the reason, and **does not move**;
4. reports the applied speed and effort in its outcome message
   (`/gripper/command_outcomes`).

Every goal sets its own limit, so a limit never carries over to a later
goal. A goal that preempts another sets the limit for itself.

Options considered and rejected:

- **A grasp-force loop.** The gateway or a controller would close a loop on
  a measured contact force. There is no force sensor on the policy path, and
  contact forces are evaluator data. Rejected.
- **A per-goal change to the MuJoCo `forcerange`.** That needs model edits
  at run time. `mujoco_ros2_control` 0.1.4 offers no interface for it.
  Rejected.
- **`parallel_gripper_controller`'s `max_effort` interface.** The simulated
  hardware exports no such interface. Rejected.

## Force build-up and the integral gain

With the target beyond the object (for example fully closed), the fingers
stop at the object. The PI output then grows until it reaches the clamp:
the proportional term from the position error, plus the integral. With the
speed tuning (Franka p = 500, i = 1000), the 50 mm cylinder leaves about
24 mm of error. Above about 12 N, the force therefore grows by only about
24 N/s, so 70 N took 2.0 s after the ramp and 100 N took 3.2 s (headless).
The Franka integral gain is raised to 3000 (commit 13):

| Franka i | 70 N reached (95 %) after ramp end | 100 N | Free-motion overshoot at 0.1 m/s | Ripple at rest |
|---|---|---|---|---|
| 1000 | 1.98 s | 3.16 s | 1.6 mm | 0.19 mm |
| 3000 | 0.49 s | 0.88 s | 2.5 mm | 0.06 mm |
| 5000 | 0.19 s | 0.43 s | 2.7 mm | 0.01 mm |

i = 3000 brings full effort within the gateway's stall timeout (1 s) and
keeps the overshoot near the 2 mm goal tolerance. The Robotiq needs no
change: at 1 and 5 N·m its force reaches the limit within 0.02 s after the
ramp (p = 150, i = 300).

When the gateway reports *stalled* (after the stall timeout), the
trajectory's target stays commanded, so the force keeps rising to the limit
after the goal ends. The effort limit is a limit, not a guaranteed force at
the moment the result is returned.

## Prototype measurements (headless)

Close at the default speed onto a grasp object to the closed end, with the
effort limit held for 1.5 s after the ramp (Franka i = 1000, Robotiq as
configured). Contact forces are simulator ground truth. *Drop* is the
object's fall within 1 s after its pedestal is removed and a 5 N downward
load is applied. 117–127 mm means the object fell out:

| Gripper | Object | Effort | Actuator force | Contact force per pad | Finger position | Drop |
|---|---|---|---|---|---|---|
| Franka | cylinder_d50 | 2 N | 2.0 N | 1.0 N | 24.8 mm | 117 mm |
| Franka | cylinder_d50 | 5 N | 5.0 N | 2.5 N | 24.8 mm | 117 mm |
| Franka | cylinder_d50 | 20 N | 20.0 N | 10.1 N | 24.5 mm | 0.3 mm |
| Franka | cube_40 | 2 N | 2.0 N | 1.0 N | 20.0 mm | 127 mm |
| Franka | cube_40 | 20 N | 19.9 N | 9.95 N | 19.6 mm | 0.2 mm |
| Robotiq | cylinder_d50 | 0.5 N·m | 0.5 N·m | pads 3.2 N, spring links 4.7 N | 0.331 rad | 52 mm |
| Robotiq | cylinder_d50 | 1 N·m | 1.0 N·m | pads 6.3 N, spring links 6.7 N | 0.333 rad | 0.8 mm |
| Robotiq | cylinder_d50 | 5 N·m | 5.0 N·m | pads 30 N, spring links 21 N | 0.350 rad | 0.6 mm |
| Robotiq | cube_40 | 0.5 N·m | 0.5 N·m | pads 6.4 N | 0.440 rad | 0.2 mm |
| Robotiq | cube_40 | 5 N·m | 5.0 N·m | pads 46 N | 0.447 rad | 0.1 mm |

Franka efforts of 70 and 100 N reached only 55 N (cylinder) and 43 N (cube)
in this window, which is the integral build-up described above. Higher
effort squeezes the soft contacts more, so the fingers close a little
further: Franka 0.6 mm, Robotiq up to 0.02 rad.

## Limits

`config/grippers.yaml` (commits 13, 14):

| Gripper | Unit | Range | Default | Reason |
|---|---|---|---|---|
| Franka hand | N (tendon force, both fingers) | 2–100 | 20 | 100 N is the actuator force range. 20 N is the PID clamp used since commit 09, so goals without an effort behave as before. |
| Robotiq 2F-85 | N·m (tendon torque) | 0.5–5 | 5 | 5 N·m is the actuator force range and the clamp used since commit 10. The unit changes from "N" (a mistake in the placeholder) to N·m. |

Efforts outside the range, zero or negative are rejected, never clipped.

## Coupling with speed

The actuator's velocity damping uses the same force budget (see
speed-control-design.md). Low effort with high speed is effort-limited: the
Robotiq at 0.5 N·m cannot follow ramps faster than about 0.2 rad/s. Such
commands are accepted, and the fingers lag the reference. The benchmarks
(WP-E) report the measured response for each combination instead of
rejecting it.

## Effects on cancellation and hold

Cancelling a goal holds the joint at its **measured** position
(control-hardening.md). On an object, that position is where the fingers
already touch it, so the proportional part of the squeeze falls back
towards zero. The integral part does not: the PID keeps it, and the squeeze
left is what the integral had built up when the hold took effect. That
depends on timing. In assignment 03C's CI runs a cancellation during a
loaded grasp left 74-110 % of the force at the cancellation request (Franka)
and 52-102 % (Robotiq); a cancellation processed late leaves more. With the
servo models (no integral) it left 0.2-20 % of the actuator limit. The
fingers never opened (`test_hold_ros.py`). This is the existing
cancellation semantics, now with a visible effect on contact force. It is
documented, not changed.

## Validation (commit 15)

Both grippers close on `cylinder_d50` towards the closed end at three effort
limits, at the default speed.

**Headless** (`grasping_simulation/test/test_effort_response.py`,
deterministic). The force is held for 2 s after the ramp. Contact forces
and object poses are simulator ground truth, read only by the test.
*Drop* is the object's fall within 1 s after its pedestal is removed (1 s
before) and a 5 N downward load is added:

| Gripper | Effort | Actuator force | Normal force per pad (left / right) | Joint position | Object displaced | Drop |
|---|---|---|---|---|---|---|
| Franka hand | 5 N | 5.00 N | 2.5 / 2.5 N | 24.8 mm | < 0.01 mm | 117.5 mm (fell) |
| Franka hand | 20 N | 20.00 N | 10.2 / 10.0 N | 24.5 mm | < 0.01 mm | 0.3 mm |
| Franka hand | 60 N | 59.67 N | 30.1 / 29.8 N | 24.2 mm | < 0.01 mm | 0.2 mm |
| Robotiq 2F-85 | 0.5 N·m | 0.50 N·m | 3.2 / 3.2 N | 0.331 rad | 0.26 mm | 52.9 mm (fell) |
| Robotiq 2F-85 | 2.5 N·m | 2.50 N·m | 15.2 / 15.2 N | 0.339 rad | 0.48 mm | 1.1 mm |
| Robotiq 2F-85 | 5 N·m | 5.00 N·m | 29.9 / 29.9 N | 0.350 rad | 0.81 mm | 0.8 mm |

The test checks:

- the actuator force is within 2 % of the effort, and never more than 0.1 %
  above it (the velocity damping adds a little while the fingers move);
- each Franka pad presses with effort / 2 within 10 %;
- the Robotiq pad force increases with effort and is symmetric;
- the object stops the fingers at the same place within 3 % of the stroke;
- the object moves less than 1 mm;
- the lowest effort loses the loaded object (> 20 mm), while the others hold
  it (< 2 mm).

The Robotiq's spring links also touch the cylinder; only the pads are
listed.

**ROS 2** (`grasping_control/test/test_effort_response_ros.py`). Goals go
through `/gripper/command` with an effort. Every closing goal ended as
`succeeded` with `stalled`, because the object stops the fingers short of
the target. 1 s later, the test (acting as evaluator) read:

| Gripper | Effort | Actuator force | Joint position | Object displaced |
|---|---|---|---|---|
| Franka hand | 5 N | 5.001 N | 24.8 mm | 0.00 mm |
| Franka hand | 20 N | 20.001 N | 24.5 mm | 0.01 mm |
| Franka hand | 60 N | 59.999 N | 24.2 mm | 0.00 mm |
| Robotiq 2F-85 | 0.5 N·m | 0.500 N·m | 0.331 rad | 0.26 mm |
| Robotiq 2F-85 | 2.5 N·m | 2.500 N·m | 0.339 rad | 0.48 mm |
| Robotiq 2F-85 | 5 N·m | 4.993 N·m | 0.350 rad | 0.81 mm |

`/evaluator/mujoco_actuators_states` reports the **actuated joint's share**
of the actuator force: the tendon applies the force with coefficient 0.5 to
each of its two joints, so the published effort is half the actuator force.
This was checked headless against MuJoCo's `qfrc_actuator`. The table shows
the actuator force (published value / 0.5). Contact forces and retention
need simulator access that ROS 2 does not expose (the pedestal cannot be
removed through ROS 2), so they are validated headless only. The ROS 2
values agree with the headless ones.

## Limitations

- Efforts are simulation behaviour, not calibrated against hardware. No
  real grasp force or motor current is claimed.
- The limit is applied through node parameters that any ROS 2 client can
  also change (control-hardening.md, Bypass paths).
- Applying the limit adds one parameter call per goal. A failure ends the
  goal as `execution_failed` before any motion.

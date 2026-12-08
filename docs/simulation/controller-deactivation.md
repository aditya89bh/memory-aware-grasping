# Gripper controller deactivation

Status: assignment 03A, commit 01. Investigates the "finger drift after
trajectory controller deactivation" left open in
[control-hardening-results.md](control-hardening-results.md) (unresolved
problem 5). The page records what happens, what was changed and which
decisions remain open.

## What happens (force_pid)

The investigation read the upstream sources at the pinned versions
(`mujoco_ros2_control` 0.1.4, `joint_trajectory_controller` 4.43.1) and
measured the behaviour through ROS 2.

1. `joint_trajectory_controller` (JTC) on deactivation aborts its active
   goal and writes its current command back to the position command
   interface. The **last reference stays in the command interface.**
2. `mujoco_ros2_control` then disables every control mode for the joint
   (`perform_command_mode_switch`). In `write()`, an actuator without an
   enabled mode is skipped, and its control value is mirrored from the
   previous step. The position PID no longer runs. **The last PID output
   stays applied to the force actuator as a constant force.** The PID's
   internal state (integral) is not reset on a mode switch, only on a
   simulation reset.
3. On reactivation, JTC by default
   (`set_last_command_interface_value_as_state_on_activation: true`) takes
   the value left in the command interface as both the current state and
   its hold reference. The PID resumes with its old integral.

So the previous **reference** is not active while the controller is
inactive, but the previous **actuator output** is. The default reactivation
then reinstates the old reference.

### Measured (before the change)

Launched with `gripper_control.launch.py`, `force_pid`. Deactivation with
`controller_manager/switch_controller`:

| Case | Franka hand | Robotiq 2F-85 |
|---|---|---|
| Deactivated at rest, free space, 3 s | no motion (< 1e-8 m) | 1e-5 rad |
| Deactivated during a slow closing (0.01 m/s, 0.2 rad/s), next 4 s | **kept moving: 29.9 → 6.5 mm** | **kept moving: 0.20 → 0.44 rad** |
| Then reactivated | **moved back to the old reference: 6.3 → 30.1 mm** | **moved back: 0.44 → 0.20 rad** |
| Deactivated while squeezing `cylinder_d50` | squeeze kept (20 N) | squeeze kept (5 N·m) |

At rest the frozen output is the holding force, so nothing moves. During a
motion the frozen output is a driving force, so the fingers keep moving
with no controller active until a joint limit, an object or a force balance
(the Robotiq's spring links) stops them. The default reactivation then
moves them to a reference the client never asked to reach again.

**Servo actuation** (`parallel_gripper_controller`, Robotiq): the position
servo keeps its last target in the control value. A goal interrupted by
deactivation therefore still completes to its target (0.41 → 0.78 rad).
Reactivation moved the joint by 0.005 rad.

## What was changed

Both force_pid controller configurations
(`config/<gripper>/controllers_force_pid.yaml`) now set
`set_last_command_interface_value_as_state_on_activation: false`. On
activation, JTC holds the **measured** position. Measured after the change:

| Case | Franka hand | Robotiq 2F-85 |
|---|---|---|
| Reactivated after the motion was stopped by the object | no motion (24.87 → 24.87 mm) | no motion (0.2865 → 0.2866 rad) |
| Reactivated while squeezing `cylinder_d50`: actuator force after 1, 3, 6, 10 s | 11.4, 12.5, 13.6, 14.8 N (from 20 N) | 4.05, 4.96, 4.96, 4.97 N·m (from 5) |

The same grasp with the upstream default stays at 20.0 N and 5.0 N·m after
reactivation.

`test/test_controller_deactivation_ros.py` (both grippers, with the
cylinder) checks:

- no drift when deactivated at rest;
- the documented motion when deactivated mid-stroke;
- no motion on reactivation;
- goals refused, without motion, while the controller is inactive;
- a kept squeeze while inactive;
- after reactivation, a grasp force above a quarter of the effort limit,
  with the fingers on the object.

No release policy was introduced. Deactivation keeps the squeeze, and
reactivation does not open the fingers.

## What is deterministic now

- **Inactive state.** The actuator applies the PID output from the
  instant of deactivation, unchanged, until the controller is reactivated.
  Entered at rest, this is a holding force and the fingers do not move.
  Entered during a motion, the fingers keep moving under that force. The
  state is determined by the moment of deactivation, not by any command.
- **Reactivation.** No motion. The controller holds the measured position.
  The PID resumes from its old internal state, so on an object the force
  first dips and then recovers.

## Not fixed: motion while inactive

Stopping the frozen force would need `mujoco_ros2_control` to write a
defined value (zero force, or hold) when a joint has no active control
mode. It has no parameter for this. The plugin interface (`update_write`)
can rewrite the control values, but it does not know which control mode is
enabled, so a plugin could not tell "inactive" from "commanded". This needs
an upstream change, and the choice of value is itself an open safety
decision (below).

## Unresolved safety decisions

1. **What should an inactive gripper actuator do?** The options are to
   keep the last output (current; holds a grasp, but continues a motion),
   to apply zero force (stops pushing, but releases a grasp, i.e. a release
   policy), or to hold position with a bounded force (that needs a
   controller, so the gripper is not inactive). This is not decided here.
2. **Reactivation during a grasp.** Holding the measured position (now)
   avoids moving to stale references, but the Franka's grasp force dips to
   about 57 % of the limit and recovers over seconds. The upstream default
   keeps the force but can move the fingers to a stale reference. The
   choice made here favours no unexpected motion. Whether a dip of this
   size is acceptable under load (retention) has not been tested.
3. **The PID state across a switch.** It is not reset upstream. Resetting
   it would remove the force dip's source and its recovery alike. This is
   not changeable from configuration.
4. **Who may deactivate the controller?** Any ROS 2 client can call
   `switch_controller`. The gateway refuses goals while the controller is
   inactive (`controller_inactive`), but it cannot prevent the switch.

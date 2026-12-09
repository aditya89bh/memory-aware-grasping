# Gripper command layer

The internal command layer (`ros2_ws/src/grasping_control`) between a
client and the simulated gripper controllers. It is temporary and
replaceable: the common gripper interface and the final application
messages and actions are designed separately.

## Supported command path

```text
client ──► /gripper/command ──► gripper_command_gateway ──► /gripper_controller/gripper_cmd ──► actuator
           (ParallelGripperCommand)  validate, check limits      (parallel_gripper_controller)
                                        │ invalid
                                        └──► goal rejected, reasons on /gripper/command_rejections
```

Start the simulation with the gateway:

```bash
ros2 launch grasping_control gripper_control.launch.py system:=franka_hand
```

Each goal is checked before anything is sent to the controller:

1. Structure and numbers (`grasping_control.validation`): one position, at
   most one velocity and one effort value, an empty name or the actuated
   joint name, and real finite values only (no NaN, no ±inf).
2. Inputs the gripper supports: a velocity or effort value is rejected as
   `unsupported` while the gripper has no such input.
3. Gripper-specific limits (`grasping_control.limits`,
   `config/grippers.yaml`), in native joint units. Bounds are inclusive.
   Out-of-range values are rejected, never clipped.

A rejected goal is refused at the goal request. Nothing is forwarded, so
the actuator does not move. `control_msgs/ParallelGripperCommand` has no
error field, so each rejection is logged and published as JSON on
`/gripper/command_rejections`:

```json
{"reason": "invalid command",
 "errors": [{"code": "out_of_range", "field": "position",
             "message": "position: 0.06 is outside [0.0, 0.04] m (out_of_range)"}]}
```

Accepted goals are executed by one of two backends, chosen by the
gripper's actuation (`gripper_control.launch.py`: `force_pid` by default for
both grippers; `actuation:=servo` selects the servo and the
`parallel_gripper` backend):

| Backend | Actuation | Execution | Speed / effort |
|---|---|---|---|
| `parallel_gripper` | `servo` (MuJoCo position servo) | the goal is forwarded unchanged to `/gripper_controller/gripper_cmd`; feedback, result and status are relayed | rejected as unsupported: the servo has no such inputs |
| `trajectory` | `force_pid` (force actuator, PID in `mujoco_ros2_control`) | a reference ramp at the commanded speed (or the default) on `/gripper_controller/follow_joint_trajectory`; after the ramp the gateway decides *reached* (within `goal_tolerance`) or *stalled* (moved less than `stall_velocity_threshold` × `stall_timeout` in the last `stall_timeout`) from the measured position | speed supported (`speed-control-design.md`); effort supported where `config/grippers.yaml` says so: before the ramp the gateway sets the PID output clamp, and a failure ends the goal as `execution_failed` without motion (`effort-control-design.md`) |

Each outcome message also reports the speed and effort limits applied
(`null` where the gripper does not support them). Cancelling a gateway goal
cancels the forwarded goal. With the trajectory
backend, the joint is then held at its measured position. The result
reports the measured position, `reached_goal` and `stalled`. Its effort
field is left empty, because no effort is measured.

## Bypass paths

The gateway is the supported path. It is not an access-control or security
mechanism: any process on the ROS graph can still reach the controller and
the simulator directly. The following paths do not pass through the
gateway:

| Path | What reaches the actuator |
|---|---|
| `/gripper_controller/gripper_cmd` action (`servo`) | goals are forwarded unchanged: out-of-range goals stall at the MuJoCo control range, and NaN is not filtered by `parallel_gripper_controller` 4.43.1 |
| `/gripper_controller/joint_trajectory` topic (`force_pid`) | joint_trajectory_controller also executes trajectories published on this topic, without any action, outcome or deadline |
| `/gripper_controller/follow_joint_trajectory` action (`force_pid`) | trajectories are executed as sent: joint_trajectory_controller enforces neither the gateway's position limits nor its speed range; the command interface limits in the URDF and the MuJoCo control range still apply |
| controller_manager services (`switch_controller`, `load_controller`, …) | a client can deactivate the gripper controller or activate another controller on the same command interface |
| `mujoco_ros2_control` services and parameters | simulation reset and node parameters |
| a different launch without the gateway | `grasping_simulation` launches remain usable on their own |
| `/mujoco_ros2_control_node` parameters `pid_gains.position.<joint>.*` (`force_pid`) | anyone can change the PID gains or the output clamp (effort limit) at run time |

With `force_pid`, deactivating the gripper controller (a `controller_manager`
bypass) leaves the actuator's last force applied. See
[controller-deactivation.md](controller-deactivation.md).

The vendored upstream packages are not modified to close these paths.

### What the project's own components guarantee (assignment 03A, commit 02)

`grasping_control/boundary.py` declares the supported interfaces
(`/gripper/command`, `/gripper/ready`) and the low-level ones (the
controller actions and topic, the simulator node's parameter services, and
`controller_manager`'s switch, load and unload services). Two tests check
it:

| Test | Checks |
|---|---|
| `test_execution_boundary.py` | no file of `grasping_control` (modules, launch files, scripts, configuration) names a low-level path, except the gateway and the declaration itself |
| `test_execution_boundary_ros.py` | on the running graph (Franka `force_pid`, Robotiq `servo`), no node except the gateway is a client of a low-level service or action, or publishes on a low-level topic; the gateway's start-up parameters are refused at run time; its timeouts are accepted |

The gateway's start-up parameters (`gripper`, `limits_file`, `backend`,
`controller_action`, `controller_name`, `controller_manager`, the readiness
timeouts and `effort_parameters_node`) are now **read-only**. Before, a
running gateway accepted a new value without using it, or, for later
reads, could in principle be redirected. Only `acceptance_timeout`,
`execution_timeout` and `cancel_timeout` can change at run time.

**Still accessible** to any ROS 2 process: every path in the table above.
Closing them would need access control at the middleware level (for
example SROS2 permissions or a separate DDS domain). Neither is configured.
No access control is claimed. Tests and clients in this project use
`/gripper/command`; tests in `grasping_simulation` exercise the controllers
directly, as the backend's own tests.

## Tests

| Test | Covers |
|---|---|
| `test_validation.py`, `test_limits.py` | unit tests of validation and limits: NaN, ±inf, non-numbers, missing, wrong dimension, unsupported inputs, unknown joints, inclusive boundaries, configuration errors |
| `test_gateway_ros.py` | Franka hand through the gateway: valid goals move the fingers; invalid goals are rejected without motion |
| `test_grasp_cycle_ros.py` | one client session through `gripper_control.launch.py` with `cylinder_d50`, for both grippers with `force_pid` and the Robotiq with `servo`: open, an invalid goal rejected without motion, a grasp (with speed and effort where supported) that succeeds as stalled and holds, a release goal preempted by another, a cancellation mid-stroke, and re-opening; every accepted goal ends in exactly one outcome with its goal id, the rejected one in one rejection |
| `test_command_rejection_ros.py` | both grippers with `force_pid`, and the Robotiq with `servo`: every invalid goal (NaN/±inf per field, just outside each bound, far out of range, missing position, extra values, speed outside its range or zero or negative, unsupported speed (servo) and effort, unknown joint names), each rejected with the expected code, its reason published, and the joint watched for 1 s without motion (< 1e-4 m Franka, < 1e-3 rad Robotiq); goals exactly at each limit are executed |

## Readiness

The gateway accepts a goal only while the gripper is ready
(`grasping_control.readiness`):

| Code | Condition |
|---|---|
| `action_unavailable` | the controller's action server is not available |
| `controller_status_unknown` | no answer from `controller_manager/list_controllers` in the last `controller_status_timeout` (default 2.0 s) |
| `controller_missing` | the gripper controller is not loaded |
| `controller_inactive` | the gripper controller is loaded but not `active` |
| `joint_states_stale` | no `/joint_states` message in the last `joint_state_timeout` (default 1.0 s) |

The defaults were first 1.0 s and 0.5 s. On the GitHub-hosted CI runner,
`list_controllers` answers took up to 1.85 s and joint-state gaps reached
1.85 s while simulations ran, so the gateway was transiently not ready and
rejected goals. A gap that long means the simulation itself stalled, and
rejecting is then correct. Tests that need a goal executed therefore wait
for `/gripper/ready` first. The timeouts were raised so that ordinary
scheduling delays are not reported as faults. Detection is slower by the
same amount.

The controller status is polled every 0.2 s, and ages are measured on a
monotonic wall clock. A controller deactivated between two polls can
therefore still be reported as ready for up to 0.2 s. A goal accepted in
that window is rejected by the controller and aborted by the gateway, so it
does not reach the actuator either. `ros2 service call /gripper/ready
std_srvs/srv/Trigger` returns the current assessment, and transitions are
logged.

`test_readiness_ros.py` (servo actuation; see Bypass paths for `force_pid`)
deactivates the gripper controller and then the joint state broadcaster
through `controller_manager`. In each case it checks
that `/gripper/ready` reports the cause within 5 s and that a goal is
rejected as `not ready` without moving the fingers. After reactivation,
goals are accepted again. Deactivating the controller itself leaves a
transient of about 0.3 mm, so the motion check starts after 1 s of settling.

## Deadlines and outcomes

Every wait in the gateway is bounded and measured on a monotonic wall clock,
not simulation time. With the default `sim_speed_factor` of 100 % the two
advance at the same rate.

| Parameter | Default | Bound |
|---|---|---|
| `acceptance_timeout` | 2.0 s | the controller must accept or reject the forwarded goal; expiry ends the goal as `timeout` and the forwarded goal is cancelled if it is accepted later |
| `execution_timeout` | 10.0 s | the forwarded goal must finish, counted from the forwarded request (until assignment 03C: from the acceptance as observed by the gateway) |
| `cancel_timeout` | 2.0 s | after a deadline expires, how long to wait for the controller to confirm the cancellation |

A goal therefore ends within `execution_timeout` + `cancel_timeout` of
starting (or `acceptance_timeout`, if that is longer and the controller does
not answer), whatever the controller does. The execution deadline used to start
when the gateway observed the acceptance, so that a short deadline bounded the
motion rather than the transport. A gateway that is stalled observes the
acceptance late, though, possibly after the motion has ended: in one CI run
(assignment 03C) a Robotiq servo goal with a 0.05 s deadline was reported as
`succeeded` that way. The deadline is now counted from the forwarded request,
which the gateway's own stalls cannot move; it includes the acceptance latency,
a few milliseconds on an unloaded host. The timeouts can be changed at run time (`ros2 param set
/gripper_command_gateway execution_timeout 5.0`). Values that are not
finite and positive are refused. A goal reads the timeouts when it starts.

A wait for an action in time counts as met only if the gateway observes the
completion by its deadline. On a loaded host the gateway's deadline timer can run late, and a
controller result that arrives after the deadline still ends the goal as
`timeout`, with a detail saying that the controller had already ended it.
No goal ends as `succeeded` after its execution deadline. How late the timer
runs is not bounded: in one CI run a 0.05 s deadline cancelled the motion
0.32 s after acceptance, by which time the Franka fingers had covered 32 of
40 mm. `test_deadlines_ros.py` therefore checks that the fingers stopped no
further than the ramp could reach by the time the goal ended, not at a fixed
position. This was found on
the CI runner: goals with a 0.05 s deadline and strokes of 0.45–0.8 s were
reported as `succeeded` (Robotiq, servo), or the deadline expired only after
the ramp had ended (Robotiq, `force_pid`).

A wait for a confirmation (that the controller ended a cancelled goal) is
different: a confirmation the gateway observes late, because the gateway
itself was stalled, is still a confirmation. A wait also ends only on the
deadline check after the one that first found it expired. After a stall of the
whole process the deadline timer can be served before a result that arrived
during the stall; the second check comes after the executor has served the
other ready callbacks. Before this change a CI run (assignment 03C) reported
"cancellation not confirmed" for a trajectory goal after a 2.6 s stall of the
gateway (its 0.05 s deadline was enforced 2.68 s after the request); the
gateway could not tell a confirmation observed late from a missing one.

Every accepted goal ends in exactly one outcome, published as JSON on
`/gripper/command_outcomes` with its duration:

| Outcome | Meaning | Action status |
|---|---|---|
| `succeeded` | the controller finished the goal | SUCCEEDED |
| `canceled` | cancelled at the client's request | CANCELED |
| `preempted` | replaced at the controller by a newer goal | ABORTED |
| `timeout` | a deadline expired; the forwarded goal was cancelled. The detail says whether the cancellation was confirmed, or whether the controller ended the goal first | ABORTED |
| `execution_failed` | the controller was unavailable, or it rejected or aborted the forwarded goal | ABORTED |

Rejection is separate: a goal that fails validation or readiness is refused
at the request and never executes (`/gripper/command_rejections`).

Measured on the Franka hand (`test_deadlines_ros.py`; `force_pid` since
commit 09, closing at 0.1 m/s, a 0.4 s ramp): with `execution_timeout`
0.05 s the goal ends as `timeout` 0.10–0.16 s after the start, with the
fingers stopped mid-stroke. Confirming the cancellation
takes up to about 0.12 s, because `parallel_gripper_controller` checks for
cancellation at 20 Hz. An earlier version counted the acceptance latency
against the execution deadline. On the slower CI runner a 0.1 s deadline
then expired before the controller had even accepted the goal, so
acceptance now has its own bound. A preempted goal was reported as
`preempted`, distinct from `canceled`.

### Cancellation and recovery

`test_cancellation_recovery_ros.py` runs on both grippers with `force_pid`,
and on the Robotiq with `servo` (the `parallel_gripper` backend), with
`execution_timeout` set to 3 s. Times in the first rows were measured before
the Robotiq's default became `force_pid` (commit 10):

| Scenario | Observed |
|---|---|
| client cancel 0.1 s (`servo`) or 0.2 s (`force_pid`) into a full closing stroke | `canceled` (CANCELED) after 0.155 s (Franka) and 0.176 s (Robotiq); the joint stops mid-stroke |
| cancel request for a finished goal | nothing is cancelled; the joint does not move |
| five consecutive goals with `execution_timeout` 0.05 s | all `timeout` (ABORTED), each with the forwarded goal cancelled during the motion |
| gripper controller deactivated 0.05 s into a goal | `servo` (Robotiq): `parallel_gripper_controller` 4.43.1 does not end its goal; the gateway ends it as `timeout` at the 3 s deadline (3.05–3.08 s), and the cancellation is confirmed. `force_pid` (both grippers): `joint_trajectory_controller` aborts its goal at deactivation, and the gateway reports `execution_failed` within 0.07–0.14 s |

What the fingers do while the controller is inactive, and on reactivation,
is described in [controller-deactivation.md](controller-deactivation.md).

After every scenario, `/gripper/ready` reports ready again (after
reactivation, in the last case), and the next goal reaches its target.

Limitations: if `acceptance_timeout` expires and the controller accepts the
goal afterwards, the controller can start moving briefly before the
gateway's cancellation reaches it. A deadline shorter than the controller's
cancellation latency (up to about 0.12 s here) can expire after the motion
has already finished; the detail then reports the controller's final
status.

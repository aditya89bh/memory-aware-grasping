# Multi-gripper ROS 2 integration

Both simulated grippers expose the same ROS 2 client interface. A client
selects the gripper at launch time and then uses the same names and types:

```bash
ros2 launch grasping_simulation simulation.launch.py system:=franka_hand
ros2 launch grasping_simulation simulation.launch.py system:=robotiq_2f85
```

| Interface | Name | Type |
|---|---|---|
| Gripper command | `/gripper_controller/gripper_cmd` | `control_msgs/action/ParallelGripperCommand` |
| Joint feedback | `/joint_states` | `sensor_msgs/msg/JointState` (position only) |
| Controllers | `joint_state_broadcaster`, `gripper_controller` | `controller_manager` |

The goal's single position is in the actuated joint's units, which differ
per gripper (Franka `finger_joint1`, m per finger, 0.04 open … 0 closed;
Robotiq `left_driver_joint`, rad, 0 open … 0.8 closed). Normalising them is
an application-interface decision and out of scope here.

Example (Franka hand, close):

```bash
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {position: [0.0]}}"
```

## Verified behaviour (`test/test_multi_gripper_integration.py`)

The same tests run against both grippers (`parallel_gripper_controller`
4.43.1, `mujoco_ros2_control` 0.1.4):

| Case | Behaviour (both grippers) |
|---|---|
| Wrong number of positions (0 or 2) | goal **rejected** |
| Position above / below the command range | accepted; MuJoCo clamps the control, the gripper stops at the limit; `SUCCEEDED`, `stalled: true`, `reached_goal: false` |
| NaN position | **accepted**; MuJoCo reports a bad control ("Nan, Inf or huge value in CTRL") and zeroes it, so the gripper moves to its ctrl-zero position (Franka: **closes**; Robotiq: opens); `SUCCEEDED`, `stalled: true` |
| +inf position | accepted; clamped to the top of the range (Franka: opens; Robotiq: closes); `stalled: true` |
| Cancel while moving | `CANCELED`; the controller holds the position it had at cancellation, the gripper stops between start and goal |
| Client-side timeout | the test helper cancels the goal when its deadline passes; the gripper stops short of the goal |
| Goal while `gripper_controller` is inactive | the action server stays available and **accepts** the goal, but it is never executed and never finishes, not even after the controller is reactivated; the gripper does not move |

Consequences for clients (the future application adapter):

- Validate goals before sending them: finite, within the gripper's range.
  The controller does not, and a NaN goal moves the gripper.
- Always use a deadline and cancel on expiry; an accepted goal is not
  guaranteed to finish.
- Treat `stalled` as "stopped before the goal", not as a grasp: it is also
  reported for out-of-range and non-finite goals and, on the Robotiq, when
  the empty pads meet.

## Simulation regression baselines

Two baselines are kept, versioned separately (commit 20 of assignment 02).
v1 is unchanged since P01; v2 covers the force-actuated models added later.

| Version | File | Models | Test |
|---|---|---|---|
| v1 | `test/data/regression_baseline.json` | position-servo models (`servo` actuation), commanded by `ctrl` | `test_regression.py` |
| v2 | `test/data/regression_baseline_v2_force_pid.json` | force-actuated models with the headless replica of the position PID (`force_pid`) | `test_regression_force_pid.py` |

### v1 (servo)

`test/test_regression.py` recomputes a fixed set of physics results for both
grippers with the MuJoCo Python bindings and compares them with
`ros2_ws/src/grasping_simulation/test/data/regression_baseline.json`:

- free closing and opening of the actuated joint in the gripper-only scene,
  sampled 0.05–1.0 s after the command changes;
- for every shared grasp test object: where the actuated joint comes to
  rest, where the object ends up and the contact normal force per gripper
  body.

MuJoCo is deterministic, so positions must agree within 1e-6 (m or rad) and
forces within 0.1 %. A 1 % change of the Franka actuator gain moves the
closing trajectory by 1.6e-4 m and is detected. The baseline records the
MuJoCo version (3.12.0); a different version fails the test explicitly.

After an intended change (model, scene or MuJoCo upgrade), regenerate the
baseline and review the diff in the same change:

```bash
python3 -m grasping_simulation.regression \
  --mjcf ros2_ws/src/grasping_simulation/mjcf \
  --output ros2_ws/src/grasping_simulation/test/data/regression_baseline.json
```

### v2 (force_pid)

`test/test_regression_force_pid.py` recomputes, for both grippers, fully
closing from open (`grasping_simulation.regression.force_cases`):

- free motion at three speeds (Franka 0.01, 0.05, 0.1 m/s; Robotiq 0.2,
  1.0, 1.5 rad/s) with the default effort;
- a grasp of every shared object at the default speed and effort;
- a grasp of `cylinder_d50` at three effort limits (Franka 5, 20, 60 N;
  Robotiq 0.5, 2.5, 5 N·m).

Each case records the measurements of
`grasping_simulation.parameter_response` (final position, whether the target
was reached, motion time, tracking error, first contact time, actuator force,
total contact normal force, object displacement). Positions must agree
within 1e-6, times within one control period (0.01 s), forces within 0.1 %
(or 1e-3 absolute). A plausibility test also checks the recorded file
itself: faster ramps finish sooner, and more effort squeezes harder without
exceeding the limit. The file states `baseline_version: 2` and
`actuation: force_pid`; v1 has neither field.

Regenerate after an intended change:

```bash
python3 -m grasping_simulation.regression --actuation force_pid \
  --mjcf ros2_ws/src/grasping_simulation/mjcf \
  --config ros2_ws/src/grasping_simulation/config \
  --output ros2_ws/src/grasping_simulation/test/data/regression_baseline_v2_force_pid.json
```

The ROS 2 path is not part of either baseline: its timing depends on
asynchronous command staging (see "Lifecycle, stepping and determinism" in
`docs/design-decisions/0003-simulation-architecture.md`). It is covered by
the launch tests, with tolerances.

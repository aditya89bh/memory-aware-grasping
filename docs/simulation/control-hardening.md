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

Accepted goals are forwarded unchanged. Feedback, result and terminal status
are relayed, and cancelling a gateway goal cancels the forwarded goal.

## Bypass paths

The gateway is the supported path. It is not an access-control or security
mechanism: any process on the ROS graph can still reach the controller and
the simulator directly. The following paths do not pass through the
gateway:

| Path | What reaches the actuator |
|---|---|
| `/gripper_controller/gripper_cmd` action | goals are forwarded unchanged: out-of-range goals stall at the MuJoCo control range, and NaN is not filtered by `parallel_gripper_controller` 4.43.1 |
| controller_manager services (`switch_controller`, `load_controller`, …) | a client can deactivate the gripper controller or activate another controller on the same command interface |
| `mujoco_ros2_control` services and parameters | simulation reset and node parameters |
| a different launch without the gateway | `grasping_simulation` launches remain usable on their own |

The vendored upstream packages are not modified to close these paths.
Tests and clients in this project use `/gripper/command`.

## Tests

| Test | Covers |
|---|---|
| `test_validation.py`, `test_limits.py` | unit tests of validation and limits: NaN, ±inf, non-numbers, missing, wrong dimension, unsupported inputs, unknown joints, inclusive boundaries, configuration errors |
| `test_gateway_ros.py` | Franka hand through the gateway: valid goals move the fingers; invalid goals are rejected without motion |
| `test_command_rejection_ros.py` | both grippers: 15 invalid goals (NaN/±inf per field, just outside each bound, far out of range, missing position, extra values, unsupported speed and effort, unknown joint names), each rejected with the expected code, its reason published, and the joint watched for 1 s without motion (< 1e-4 m Franka, < 1e-3 rad Robotiq); goals exactly at each limit are executed |

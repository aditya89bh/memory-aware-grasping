# grasping_control

Internal gripper command layer used by the simulation. It sits between a
client and the gripper controllers and refuses commands that must not reach
an actuator.

**Temporary and replaceable.** The common gripper interface and the final
application architecture are designed separately; nothing here is a final
application-level message, action or API.

| Module | Purpose |
|---|---|
| `validation` | structural and numerical validation of a gripper command |
| `limits` | gripper-specific ranges from `config/grippers.yaml`; out-of-range commands are rejected, never clipped |
| `gateway` | `gripper_command_gateway` node: `/gripper/command`, validates goals and forwards accepted ones to the controller |

Launch: `ros2 launch grasping_control gripper_control.launch.py system:=<gripper>`.
Design and bypass paths: [docs/simulation/control-hardening.md](../../../docs/simulation/control-hardening.md).

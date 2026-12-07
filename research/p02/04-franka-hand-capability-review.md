# Franka Hand: ROS 2 capability review and initial comparison

Status: static source review; proposed interface decisions
Date: 2026-12-07
Phase: P02-A

## Sources

Official Jazzy branch: https://github.com/frankarobotics/franka_ros2/tree/jazzy
Tree identifier returned by GitHub: 8c946641bdedaf20c35604d8bc5a809117e4ed6c. Files were retrieved from the Jazzy branch; pin an immutable compatible dependency revision before implementation.
- https://github.com/frankarobotics/franka_ros2/blob/jazzy/franka_msgs/action/Grasp.action
- https://github.com/frankarobotics/franka_ros2/blob/jazzy/franka_msgs/action/Move.action
- https://github.com/frankarobotics/franka_ros2/blob/jazzy/franka_msgs/action/Homing.action
- https://github.com/frankarobotics/franka_ros2/blob/jazzy/franka_gripper/src/gripper_action_server.cpp
- https://github.com/frankarobotics/franka_ros2/blob/jazzy/franka_gripper/config/franka_gripper_node.yaml
- https://github.com/frankarobotics/franka_ros2/blob/jazzy/franka_gripper/scripts/fake_gripper_state_publisher.py
- https://github.com/frankarobotics/franka_ros2/blob/jazzy/franka_gripper/launch/gripper.launch.py
- [Robotiq capability review](03-robotiq-2f85-capability-review.md)

## Findings

1. Franka uses opposing parallel fingers, unlike the coupled articulated Robotiq mechanism.
2. Native actions homing, move and grasp call libfranka. The real gripper node is separate from the arm ros2_control hardware path; do not assume the vendor hand is itself controlled through ros2_control.
3. Grasp.action accepts total width in metres, speed in metres per second, commanded force in newtons and epsilon tolerances. Move.action accepts width and speed.
4. Inner and outer grasp epsilon specify width tolerances. Treat these as optional device-specific parameters, not universally available controls.
5. Native action feedback reports current total width. JointState publishes half the total width for each finger (action server lines 261-277).
6. Published joint velocity and effort are hard-coded zeros, not measured observations. The generic gripper action feedback/result also sets effort to zero. Any derived velocity requires timestamp and freshness validation.
7. Motor current is not exposed by the inspected action server. Do not infer current from effort commands.
8. Native action returns success and error, not proof of post-lift retention. No continuous object-detection status or direct slip signal was identified in this ROS interface. This does not establish that the underlying SDK lacks additional state.
9. Stop service and action cancellation call libfranka stop. Validate cancellation, timeout and safe-state behavior in simulation and on hardware separately.
10. Fake hardware launch substitutes a publisher with constant positions 0.035 m per finger and zero velocity/effort. It is not an actuated physics simulation.

## Additional important interface detail

The generic control_msgs/action/GripperCommand path doubles the requested position to obtain total width (line 167), then uses default speed and either move or grasp depending on direction (lines 189-194). Its feedback/result uses total width (lines 233, 284). Verify round-trip semantics and do not blindly substitute this action for the native Grasp action. Prefer native actions for the initial real-hardware adapter. Default configuration specifies state publication at 15 Hz and feedback at 30 Hz; these are configured rates, not measured timing guarantees.

## Comparison

| Capability | Franka Hand native ROS action server | Robotiq 2F-85 inspected driver |
|---|---|---|
| Primary position command | total width, m | knuckle angle, rad; optional normalized register |
| Speed command | m/s | limit/register setting |
| Grip command | force request, N | current-threshold setting |
| Actual contact force | not exposed | not exposed |
| Actual position | width, m | joint angle, rad |
| Measured velocity | unavailable; zero placeholder | unavailable; zero placeholder |
| Motor current | not exposed | A |
| Object detection | action success is limited evidence | hardware object status |
| Grasp width tolerances | native epsilon | no equivalent native epsilon established |
| Fault evidence | action errors | fault code and severity |
| Low-level integration | vendor libfranka action server | ros2_control driver |
| Post-lift retention | independent evidence needed | independent evidence needed |

## Proposed common interface

Use semantic command fields and explicit capabilities, not a universal force scalar. Preserve native values, units, device identity, validity, timestamp and provenance. A capability distinguishes commandable, observable, estimated and unavailable signals. Do not substitute zero for unavailable data.

For P02, define a task-level execute-grasp action only if justified by orchestration needs; use standard/vendor actions below it. Define outcome evidence separately from action completion, with SUCCESS, FAILURE and UNKNOWN. For the first experiments, use a fixed external grasp pose and bounded parameter profiles. Same-gripper retrieval precedes cross-gripper transfer; raw force/current thresholds cannot be copied between devices. No universal width mapping is assumed for Robotiq without calibration.

## Simulation and experimental requirements

Use ROS 2-native task orchestration with MuJoCo as an actuated backend. A simulated ros2_control interface may differ from the real Franka vendor action server; an adapter must preserve the declared application contract. Mask simulator-only feedback, including exact contact force, unless an equivalent real observation is justified. Ground truth stays evaluator-only; privileged labels, if used for memory training, require a separately identified experimental arm. Verify that each advertised command actually changes behavior.

## Limitations and next steps

No build, execution, hardware tests or simulation validation performed. Source review covers the Jazzy vendor interface, not every libfranka API or model variant. Panda/FR3 compatibility and dependency versions require validation. Next: freeze the minimal capability contract and inspect standard Jazzy parallel gripper and MuJoCo interfaces before designing memory and application messages. These are proposed engineering decisions, not verified research novelty.

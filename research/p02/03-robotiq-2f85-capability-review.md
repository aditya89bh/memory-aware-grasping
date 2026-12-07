# Robotiq 2F-85: ROS 2 capability review

Status: source review, not hardware validation
Date: 2026-12-07
Phase: P02-A

## Sources and reproducibility

Official driver: https://github.com/robotiq/robotiq-ros
SDK: https://github.com/robotiq/grippers
ROS index: https://index.ros.org/r/robotiq-ros/
Inspected main tree identifier returned by GitHub: 2aa9724d6f74a24595ae1eadd9eae0176d447966. Files were fetched from the default branch; an immutable dependency revision must be selected before implementation.

Source locations:
- https://github.com/robotiq/robotiq-ros/blob/main/README.md (command and status sections, lines 349-439 at inspection)
- https://github.com/robotiq/robotiq-ros/blob/main/grippers/robotiq_driver/src/hardware_interface.cpp (state interfaces and read path, approximately lines 83-88, 556-565, 622-628)
- https://github.com/robotiq/robotiq-ros/blob/main/grippers/robotiq_description/config/robotiq_controllers.yaml
- https://github.com/robotiq/robotiq-ros/blob/main/grippers/robotiq_description/urdf/2f_85.ros2_control.xacro
- https://github.com/robotiq/robotiq-ros/blob/main/grippers/robotiq_controllers/src/object_status_goal.cpp
- https://github.com/robotiq/robotiq-ros/blob/main/grippers/robotiq_controllers/src/gripper_status_broadcaster.cpp

## Ten findings

1. The existing coupled articulated mechanism provides mechanical adaptability; do not redesign it.
2. The vendor driver supports Jazzy and ros2_control. Reuse existing interfaces.
3. ParallelGripperCommand accepts position and optional velocity and effort limits. The vendor also offers a normalized action. These are commands, not proof of achieved physical quantities.
4. Effort maps to a motor-current threshold register, not directly measured contact force. Closing speed affects actual force.
5. The native position is the driven knuckle angle, approximately 0 open to 0.7929 rad closed in the shipped description. Normalized position represents the register fraction, not a calibrated aperture in metres.
6. The status block does not report velocity; hardware_interface.cpp sets velocity to zero. Treat this as unavailable measured velocity; any finite-difference estimate requires timestamps and validity checks.
7. Motor current is available in amperes (10 mA per register count); do not equate it to measured contact force.
8. Object status codes: 0 moving, 1 detected during opening, 2 detected during closing, 3 requested position reached. These provide contact-related evidence, not guaranteed retention after lift. Action stalled/reached_goal semantics depend on use_object_status and position tolerance; repeated goals may reuse the previous result.
9. Fault code and severity are exposed. Missing/stale readings are unknown, not healthy. The status broadcaster can stop publishing on communication failure. Reject unsafe commands and keep fault handling independent of memory.
10. Mock and topic-based configurations do not export all real status signals. Mock speed/effort may be ignored; topic-based configurations do not claim those interfaces. Neither is sufficient evidence of physically adaptive gripping.

## Capability contract proposal

| Field | Meaning | Availability |
|---|---|---|
| target_joint_position | rad, knuckle angle | command |
| target_normalized_position | register fraction 0..1 | vendor command |
| speed_limit | native or normalized setting | command, hardware dependent |
| effort_limit | native grip threshold or normalized setting | command, hardware dependent |
| actual_joint_position | rad | observed |
| actual_velocity | rad/s | unavailable as measured signal |
| estimated_velocity | rad/s | optional derived signal |
| motor_current | A | observed on vendor hardware |
| object_status | enumerated status | observed on vendor hardware |
| gripper_fault / severity | vendor codes | observed on vendor hardware |
| contact_force | N | unavailable directly |
| object_retention | task-level outcome | requires independent evidence |

Jazzy action: control_msgs/action/ParallelGripperCommand, typically /robotiq_gripper_controller/gripper_cmd.
Vendor normalized action: /robotiq_gripper_controller/normalized_gripper_cmd.
Status: /robotiq_gripper_status_broadcaster/status, robotiq_msgs/msg/GripperStatus.
Joint state: /joint_states and available dynamic interfaces via /dynamic_joint_states.

## Implications for memory and experiments

- Store native command values, units, meaning, gripper identity, configuration version, timestamps and observation availability.
- Keep requested values separate from accepted/applied values and observed feedback.
- Do not transfer raw effort values as equivalent forces between grippers.
- Record command result separately from task outcome. An uncertain outcome remains UNKNOWN.
- Simulator ground truth must remain evaluator-only. If ground truth labels are used to train memory, explicitly classify that experiment as privileged supervision and compare separately against realistic outcome evidence.
- Start with bounded parameter profiles and deterministic retrieval; avoid unrestricted force escalation.
- Handle stale feedback, cancellation, retries, command saturation, missing signals and faults independently of memory.
- Validate MuJoCo command response for each advertised capability; never report simulated contact force as a real hardware signal. Any emulated object status must be labelled and validated.
- Compare fixed, tuned reactive and memory-aware policies using the same observations, tasks, budgets and initial conditions.

## Next steps

Inspect Franka Hand ROS 2 actions and feedback; compare the two hardware contracts; review standard action and simulation integration; specify outcome evidence, episode schema, adaptation policy and benchmarks before freezing custom ROS interfaces.

## Limitations

Static source inspection only. No driver build, physical test, calibrated force mapping or MuJoCo integration test was performed. Exact upstream revision and SDK compatibility need verification during dependency selection. Proposed research gaps are not established novelty.

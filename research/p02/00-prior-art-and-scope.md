# P02-A: Prior Art and Research Scope

- Status: draft for review
- Date: 2026-12-07
- Phase: P02-A, architecture and research
- Repository: [memory-aware-grasping](https://github.com/aditya89bh/memory-aware-grasping)

## 1. Purpose

Define a technically distinct, ROS 2-native software framework that uses persistent grasp experience to improve the execution of grasps with existing grippers.

This document is a research and architecture draft. It does not authorize implementation yet.

## 2. Important prior art

### 2.1 Continual Learning for 6-DoF Grasp Synthesis via Experience and Demonstrations (CoRL 2026)

Paper: https://arxiv.org/abs/2610.01301

Code:
- https://github.com/giuschio/graspcl-model-public
- https://github.com/giuschio/grasp-env-public

The work stores successful and unsuccessful grasp outcomes in a learned embedding space. It uses that memory to score candidate 6-DoF grasp poses and can recall demonstrations as additional grasp proposals. It reports simulation and real-robot evaluation with more than 1,500 real-world grasp attempts.

**Implication:** A general claim that memory of past grasp outcomes improves future grasping is not novel. Reimplementing memory-based grasp-pose scoring would duplicate a substantial part of this work.

**Difference proposed here:** This project will not generate, select, or score 6-DoF grasp poses. It will receive a grasp target from an external planner and focus on the gripper execution stage: selecting and adapting gripper command parameters, observing execution feedback, recording outcomes, and using prior episodes to improve later attempts.

### 2.2 AdaGrasp: Learning an Adaptive Gripper-Aware Grasping Policy (ICRA 2021)

Project: https://adagrasp.cs.columbia.edu/

AdaGrasp studies grasp policies that generalize across different gripper geometries. It is relevant to multi-gripper support, but its central focus is gripper-aware grasp pose generation rather than persistent experience-based adaptation of gripper actuation.

**Implication:** Supporting multiple grippers alone is not a research contribution. Our evaluation must show how experience is represented, constrained by each gripper's capabilities, and used to improve execution.

### 2.3 Adaptive force and slip control

Relevant examples include:
- Continual learning of vacuum grasps from grasp outcomes (2022): https://doi.org/10.1109/RAAI56146.2022.10092970
- Bioinspired trajectory modulation for effective slip control in robot manipulation (2025): https://www.nature.com/articles/s42256-025-01062-2
- Calibration-free per-finger force-feedback slip control (2026): https://pmc.ncbi.nlm.nih.gov/articles/PMC12926654/

These works show that force adjustment and slip recovery are established research areas. The proposed work should focus on persistent, reusable experience and hardware capability-aware execution, not claim to invent force control or slip detection.

## 3. Proposed research question

Given a grasp pose supplied by an external planner, can a persistent experience system improve the success and efficiency of gripper execution under changing object and contact conditions?

Sub-questions:

1. Does stored experience improve performance over fixed gripper parameters?
2. Does persistent memory improve performance over a reactive controller that uses only current feedback?
3. Can experience be transferred between gripper models without treating their command parameters as physically identical?
4. How does the system behave when its available feedback is incomplete or uncertain?
5. Does performance remain stable as the experience store grows and operating conditions change?

## 4. Scope boundaries

### Included

- Existing grippers and their vendor drivers.
- A common, capability-aware software interface.
- Gripper command selection and adaptation.
- Collection of command, feedback, context, and outcome data.
- Persistent experience storage and retrieval.
- Simulation-based testing with MuJoCo.
- ROS 2 integration using Jazzy and ros2_control.
- Comparisons against fixed and reactive non-memory baselines.

### Excluded from the initial scope

- Designing or manufacturing a new gripper.
- Generating or ranking 6-DoF grasp poses.
- Replacing MoveIt 2 or a robot arm motion planner.
- Assuming all grippers support force sensing or identical control modes.
- Claiming general support for every gripper based on two test models.

The first experiments should use a fixed, externally supplied grasp pose. This isolates the effect of gripper execution and memory.

## 5. Candidate grippers

Initial candidates:

1. Franka Panda Hand.
2. Robotiq 2F-85.

Both have public MuJoCo models in Google DeepMind's MuJoCo Menagerie:
- https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_emika_panda
- https://github.com/google-deepmind/mujoco_menagerie/tree/main/robotiq_2f85

The two models provide a practical starting point for comparing gripper geometry and different ROS 2 driver interfaces while keeping the robot arm and task setup controlled.

### Important capability differences

**Franka Hand**
- ROS 2 actions include homing, move, and grasp.
- The grasp action accepts target width, speed, force, and width tolerances.
- Its result reports whether the grasp action succeeded.

Documentation: https://frankarobotics.github.io/docs/doc/franka_ros2_jazzy/franka_msgs/doc/index.html

**Robotiq 2F-85**
- The Robotiq ROS 2 driver supports Jazzy and uses the parallel gripper command action.
- Its driver exposes object-detection-related status.
- On the 2F-85, position is represented as the driven knuckle joint angle, not opening width in millimetres.
- The effort setting is a motor-current threshold setting, not a direct measurement of contact force. Motor current must not be presented as measured grip force.

Driver: https://github.com/robotiq/robotiq-ros

**Design consequence:** The common interface must describe each gripper's capabilities and parameter semantics. It must not pretend that a Franka force command and a Robotiq effort threshold are interchangeable physical quantities.

## 6. ROS 2 and MuJoCo foundation

The Jazzy documentation for mujoco_ros2_control describes a MuJoCo system interface for ros2_control, including joint position, velocity and effort interfaces, sensor support, simulation control services, and headless operation.

Documentation: https://control.ros.org/jazzy/doc/mujoco_ros2_control/doc/index.html

Hardware interface details: https://control.ros.org/jazzy/doc/mujoco_ros2_control/mujoco_ros2_control/docs/hardware_interface.html

The Jazzy parallel gripper action controller supports position-only grippers and can optionally claim velocity and effort interfaces.

Documentation: https://control.ros.org/jazzy/doc/ros2_controllers/parallel_gripper_controller/doc/userdoc.html

The MuJoCo integration documentation describes constraints and configuration for gripper mimic joints. The URDF-to-MJCF conversion utility is explicitly experimental, so models should be validated rather than assumed to convert correctly.

## 7. Outcome measurement: a critical design requirement

A gripper action completing successfully is not the same as an object being securely grasped.

The system must distinguish:

- **Command result:** Was the requested gripper action accepted and completed?
- **Observed gripper state:** What position, velocity, effort setting, or object-detection feedback did the driver report?
- **Task outcome:** Was the object actually lifted and retained as required?

For simulation, the benchmark evaluator may use MuJoCo ground truth to label object retention, slip, and drop. That evaluator data must not be exposed to the adaptive policy if it would be unavailable on real hardware.

For real hardware, outcome confidence must depend on available evidence such as driver object detection, tactile sensing, wrist force/torque, or post-lift visual verification.

Use three outcome states initially:
- SUCCESS
- FAILURE
- UNKNOWN

Do not force uncertain attempts into a binary label.

## 8. Initial experimental comparison

Compare three systems under the same initial conditions and trial budget:

1. **Fixed baseline:** Uses fixed gripper command parameters.
2. **Reactive baseline:** Uses current feedback but does not retain experience between attempts.
3. **Memory-aware system:** Uses current feedback plus relevant persistent past experiences.

Measure:
- Grasp success rate.
- Slip and drop rate.
- Object damage or excessive-contact proxy in simulation.
- Time per grasp.
- Number of attempts required to adapt.
- Performance on previously unseen object conditions.
- Transfer between gripper models.
- Retention of earlier performance after new experiences are added.

Use paired scenes, controlled random seeds, and equal trial budgets. Report uncertainty rather than relying on a single aggregate success percentage.

## 9. Tentative package responsibilities

Names and boundaries are provisional until the architecture review.

| Package | Responsibility |
|---|---|
| grasping_interfaces | Application-level ROS 2 messages and actions, only where standard interfaces are insufficient |
| grasping_core | Capability model, parameter constraints, adaptation policy, and outcome semantics |
| grasping_memory | Persistent episode storage, retrieval, and schema versioning |
| grasping_adapters | Translation between the common application interface and vendor/simulation interfaces |
| grasping_simulation | MuJoCo models, scenes, simulation configuration, and simulator-only evaluation |
| grasping_benchmarks | Repeatable experiments, baselines, metrics, and result generation |

Vendor drivers and ros2_control remain responsible for low-level hardware control. The project must not fork or replace them without a demonstrated need.

## 10. Initial architecture principles

1. Keep grasp-pose generation outside this project.
2. Keep vendor drivers unchanged.
3. Describe capabilities explicitly rather than assuming them.
4. Preserve native units and semantics in stored experience.
5. Normalize parameters only where a defensible physical mapping exists.
6. Enforce hard command limits independently of memory.
7. Separate policy-visible observations from simulator-only ground truth.
8. Store both successful and failed attempts, with an unknown state for uncertain outcomes.
9. Make memory persistent across process restarts.
10. Start with a simple, inspectable retrieval and adaptation method before considering learned embeddings or more complex models.

## 11. Open decisions for architecture review

- Whether the first implementation should support both candidate grippers in simulation immediately, or validate one end-to-end before adding the second.
- Which object context can be reliably observed without adding a dedicated perception system.
- Which command parameters are genuinely comparable across grippers.
- Which outcome signals are available in simulation and on each real driver.
- Whether the first adaptive method should select among bounded parameter profiles or update individual parameters incrementally.
- Which custom ROS 2 interfaces are necessary after reviewing existing standard messages and actions.

## 12. Current recommendation

Proceed with a gripper-execution adaptation framework, not a general memory-based grasp-pose planner.

First validate the research gap and the observable signals. Then freeze package boundaries and interface definitions. Only after that should the first ROS 2 interface package be implemented.

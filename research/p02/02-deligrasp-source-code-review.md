# P02-A: DeliGrasp Source-Code Review

- Status: reviewed source snapshot; findings for discussion
- Date: 2026-12-07
- Reviewed repository: https://github.com/deligrasp/deligrasp
- Reviewed branch: main
- Related paper: https://proceedings.mlr.press/v270/xie25a.html
- Related project page: https://deligrasp.github.io/
- Related research scope: [P02 prior-art and scope](00-prior-art-and-scope.md)

## Executive summary

DeliGrasp is a close prior-work reference. It already implements adaptive gripper execution using object-property estimates, force feedback, aperture changes, and a bounded iterative grasp procedure.

We must not claim that this project invents adaptive gripping, force adjustment, compliance-aware grasping, or feedback-based grasp execution.

The possible distinction for memory-aware-grasping is persistent experience reuse across separate grasp episodes and across different gripper models, with explicit capability and safety constraints. That distinction still requires a wider literature review.

## Ten findings

### 1. DeliGrasp starts with object properties, not remembered grasp episodes

The paper's pipeline takes an object description and a grasp verb. An LLM estimates mass, friction coefficient, and compliance/spring constant. A second LLM stage turns the structured description into executable Python code that controls aperture, force, and compliance.

**What this means:** DeliGrasp selects a grasp policy using inferred physical properties. It is not simply a fixed-force controller.

**Implication for our project:** We should not duplicate LLM-based object-property estimation or LLM-generated grasp code as our main contribution. We should investigate what a controller can learn from its own observed execution outcomes over multiple episodes.

Paper: https://proceedings.mlr.press/v270/xie25a.html

### 2. DeliGrasp includes perception and grasp-pose selection

The paper uses RGB-D perception, OWL-ViT, Segment Anything, point-cloud processing, and PCA to estimate object geometry, grasp orientation, and minimum grasp width.

**What this means:** Its full system includes more than gripper control.

**Implication for our project:** Keep grasp-pose generation outside our initial scope. Accept a target pose and object context from an external planner, then focus on how the gripper executes that target.

Paper: https://openreview.net/pdf/3c8ca379a439489dc5764559c52e8e5999bc9533.pdf

### 3. The adaptive controller already adjusts force and aperture

The paper describes a closed-loop procedure. It starts near the estimated object width, compares measured contact force with a target minimum force, then increases output force and closes the aperture in small increments until the target is reached.

The force target is estimated from object mass and friction. The increment size is informed by estimated compliance.

**What this means:** Incremental closure, force adjustment, and feedback-based stopping are existing techniques.

**Implication for our project:** Our research cannot be framed as inventing adaptive force/aperture control. The test must be whether experience from earlier episodes improves parameter selection over a strong reactive controller.

Paper: https://openreview.net/pdf/3c8ca379a439489dc5764559c52e8e5999bc9533.pdf

### 4. The physical validation is centred on one gripper and one robot arm

The paper's hardware platform is a UR5 robot with the MAGPIE two-finger gripper. MAGPIE has a palm-mounted Intel RealSense D-405 camera and two Dynamixel AX-12 motors. The paper describes force control and sensing through motor-current/load feedback and a four-bar linkage.

The paper explicitly says that the algorithm is intended to be gripper-agnostic but has not been validated on other end effectors.

**What this means:** A claim of hardware independence is not established by the paper's physical experiments.

**Implication for our project:** Cross-gripper execution is a meaningful engineering and evaluation question. However, supporting more grippers alone is not enough to establish research novelty.

Paper: https://proceedings.mlr.press/v270/xie25a.html

### 5. Its force feedback depends on hardware-specific calibration

In magpie/gripper.py, the implementation reads Dynamixel motor load values and converts them to estimated contact force using empirical conversion functions. The gripper class also contains motor IDs, serial-port setup, aperture geometry, calibration constants, speed, torque limits, and compliance settings.

**What this means:** The reported force is not a universal value that can be copied to another gripper. It depends on the MAGPIE mechanism and its calibration.

**Implication for our project:** Every adapter must preserve native units and semantics. A motor-current limit, motor-load estimate, commanded effort, and measured contact force must be represented as different quantities unless a validated conversion exists.

Code:
- https://github.com/deligrasp/deligrasp/blob/main/magpie/gripper.py
- https://github.com/deligrasp/deligrasp/blob/main/magpie/ax12.py

### 6. The source code records grasp episodes, but logging is not experience memory

The deligrasp() method builds a per-attempt log containing timestamps, aperture, gripper velocity, contact-force readings for both fingers, applied force, and a value labelled k. The web server serializes this log to JSON. Other utilities record observations, actions, and images for datasets.

**What this means:** DeliGrasp does collect useful experience data. We must acknowledge this rather than claiming that it does not record past interactions.

**What I did not find in the inspected default-branch source:** A persistent episode-retrieval path that searches earlier grasp attempts and uses those retrieved episodes to adapt a later grasp. The log is stored/exported, but the inspected execution path does not retrieve prior logs to select the next grasp policy.

**Implication for our project:** The possible distinction is not recording data. It is turning validated historical episodes into bounded, reusable decisions in later grasp attempts.

Code:
- https://github.com/deligrasp/deligrasp/blob/main/magpie/gripper.py
- https://github.com/deligrasp/deligrasp/blob/main/webserver/server_util.py
- https://github.com/deligrasp/deligrasp/blob/main/webserver/server.py

### 7. The paper's policy is not updated from one completed attempt to the next

The paper states that each grasp policy is generated once without feedback, because a failed grasp on a delicate object may cause irreversible deformation. This does not mean the gripper has no feedback during execution: the controller uses contact-force feedback within an individual grasp.

**What this means:** DeliGrasp adapts within a grasp attempt, but its paper does not describe a persistent memory loop that learns from the outcome of one completed attempt and uses that episode to improve the next policy.

**Implication for our project:** This is the most direct candidate distinction to investigate: safe, persistent learning across episodes, with a strong non-memory adaptive baseline.

Paper: https://openreview.net/pdf/3c8ca379a439489dc5764559c52e8e5999bc9533.pdf

### 8. Its slip-checking and motion scope need to be described precisely

The paper describes force-based slip-related reasoning. The check_slip() implementation in the inspected code examines recorded motor-load values against a force threshold while the gripper closes. It is not a direct measurement of object motion from a tactile slip sensor.

The paper also states that the controller is employed while the robot is at rest; synchronising it with robot motion for in-motion slip detection is future work.

**What this means:** We should not describe every force-threshold check as direct slip sensing.

**Implication for our project:** Define separate outcome signals: command completion, gripper contact/effort feedback, object movement or retention, and task-level success. Use SUCCESS, FAILURE, and UNKNOWN when evidence is insufficient.

Paper: https://openreview.net/pdf/3c8ca379a439489dc5764559c52e8e5999bc9533.pdf

### 9. The code snapshot and paper contain an apparent stiffness-calculation discrepancy

The paper describes measured compliance as a force-to-displacement ratio, k = F_c / Δx.

In the inspected magpie/gripper.py implementation, the logged quantity named k is calculated as mean force multiplied by aperture change and then multiplied by 1000. Since the local variable distance is the absolute aperture change, this expression does not match the paper's stated force/displacement relationship dimensionally.

**What this means:** The public code snapshot may be stale, may contain an implementation error, or may use a different convention that is not explained in the code.

**Implication for our project:** Do not copy this calculation or reuse the logged k value as a validated physical stiffness measurement. Use the paper's stated definition as the reference and independently verify any implementation.

Paper: https://openreview.net/pdf/3c8ca379a439489dc5764559c52e8e5999bc9533.pdf

Code:
- https://github.com/deligrasp/deligrasp/blob/main/magpie/gripper.py

### 10. The experiment is valuable but limited in breadth

The paper evaluates 12 delicate and deformable objects with 10 trials per object and reports that DeliGrasp is better or on par with its baselines on 10 of 12 objects. It also reports failure cases, including objects where the estimated force is insufficient or excessive. The paper notes that object-property estimates are imperfect and that its spring-constant predictions are not comprehensively validated against independently measured ground truth.

The code snapshot is a hardware-specific research implementation. The inspected repository contains no ROS 2 package manifest, rclpy implementation, or ros2_control integration.

**What this means:** DeliGrasp is a meaningful experimental baseline, not a drop-in ROS 2-native multi-gripper framework.

**Implication for our project:** Reuse the research lessons, not its hardware-specific control implementation. Build on ROS 2 Jazzy and test multiple grippers with a reproducible benchmark, while avoiding claims that the benchmark or multi-gripper support alone is novel.

Paper:
- https://proceedings.mlr.press/v270/xie25a.html
- https://openreview.net/pdf/3c8ca379a439489dc5764559c52e8e5999bc9533.pdf

Code:
- https://github.com/deligrasp/deligrasp

## Important clarification: the word "memory" in the source

The repository uses py_trees composites with a memory=True argument in behavior-tree sequences. This is behavior-tree execution state: it controls whether a sequence resumes from its previous child when ticked again. It is not persistent memory of previous grasp episodes and does not retrieve earlier successful or failed grasps to improve future parameter selection.

## DeliGrasp comparison with memory-aware-grasping

| Capability | DeliGrasp | Proposed project |
|---|---|---|
| Object-property estimation | LLM-based estimates | Not required initially |
| Grasp-pose generation | Included in full pipeline | External planner supplies target |
| Adaptive aperture/force execution | Yes | Reuse as baseline and build on it |
| Current-attempt feedback | Yes | Yes, capability-dependent |
| Per-attempt trajectory logging | Yes | Yes |
| Persistent episode retrieval for later attempts | Not found in inspected source | Core investigation |
| Cross-gripper physical validation | Not demonstrated in paper | Planned evaluation |
| ROS 2-native architecture | Not found in inspected source | Required |
| Comparison against a strong reactive baseline | Paper includes adaptive baselines | Required |

## What we can reuse conceptually

1. Estimate or receive object properties as context, but do not require an LLM in the first implementation.
2. Use bounded aperture and effort adjustments.
3. Record time-series feedback during each grasp attempt.
4. Treat force estimates as hardware-specific and calibrated.
5. Separate object deformation risk from object slip risk.
6. Compare against a reactive controller, not just a fixed controller.

Do not copy code into our repository without checking its licence and dependencies. The top-level repository has an MIT licence, while some individual files carry separate Apache-2.0 headers. Preserve applicable notices if any code is reused.

## Research implications for memory-aware-grasping

The candidate research contribution should be narrowed to:

**A ROS 2-native, capability-aware experience layer that uses validated outcomes from previous gripper-execution episodes to select safe starting parameters for later executions, and measures whether this improves performance over a well-tuned reactive adaptive controller.**

This is a candidate contribution, not yet a verified novelty claim.

## Next steps after this review

1. Inspect the Robotiq 2F-85 driver and Franka Hand ROS 2 interfaces in detail.
2. Create a capability table using only documented commands and feedback.
3. Decide which episode fields are common across grippers and which remain hardware-specific.
4. Define a persistent episode schema with units, calibration identity, context, action history, outcome evidence, confidence, and software/model version.
5. Design a safe retrieval and adaptation method with hard limits and a fallback to the reactive controller.
6. Define fixed, reactive, and memory-aware benchmark baselines with equal trial budgets.
7. Only then freeze ROS 2 messages, actions, services, and package responsibilities.

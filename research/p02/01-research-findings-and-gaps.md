# P02-A: Research Findings and Gaps

- Status: preliminary synthesis
- Date: 2026-12-07
- Phase: P02-A, architecture and research
- Related document: [Prior Art and Research Scope](00-prior-art-and-scope.md)

## Purpose

This document consolidates the initial research findings that shape the proposed memory-aware grasping project. It distinguishes established capabilities from potential research opportunities. The gaps below are hypotheses for further investigation, not claims of scientific novelty.

## 1. Universal gripper interfaces already exist

**Finding:** ROS End-Effector 2 and existing ROS 2 control packages provide abstractions for commanding different end effectors and grippers.

**Insight:** Rebuilding a basic universal gripper interface would duplicate existing infrastructure.

**Potential gap:** A capability-aware application layer could describe what each gripper can command and observe, then use that description when selecting adaptation strategies.

References:
- https://github.com/ADVRHumanoids/ROSEndEffector2
- https://github.com/ros-controls/ros2_controllers

## 2. Adaptive gripping is established work

**Finding:** Existing systems adjust gripping force, position, speed or other parameters using object information and available feedback.

**Insight:** Dynamic force adjustment alone is not a sufficient research contribution.

**Potential gap:** Determine whether persistent experience improves parameter selection beyond a well-tuned reactive controller that uses only current feedback.

References:
- https://github.com/deligrasp/deligrasp
- https://proceedings.mlr.press/v270/xie25a.html

## 3. Memory-based grasp learning already exists

**Finding:** Research on continual learning for 6-DoF grasp synthesis stores and retrieves previous grasp experiences to improve grasp-pose prediction.

**Insight:** Storing successful and unsuccessful grasp attempts, or showing that memory can improve grasping in general, is not novel by itself.

**Potential gap:** Focus on the execution stage after an external planner has supplied a grasp pose. Investigate whether experience can improve gripper command selection, execution feedback interpretation and subsequent attempts.

References:
- https://giuschio.github.io/cl_grasping/
- https://github.com/giuschio/graspcl-model-public

## 4. Grippers have different mechanical and control capabilities

**Finding:** Grippers differ in geometry, actuation, command semantics, feedback and driver interfaces.

**Insight:** Numerically identical command values do not necessarily produce equivalent physical behaviour across grippers. A motor-current threshold must not be described as a measured contact force unless the hardware provides a validated force measurement.

**Potential gap:** Build an explicit capability description and ensure that adaptation and memory retrieval respect the units, limits and semantics of each gripper.

References:
- https://frankarobotics.github.io/docs/doc/franka_ros2_jazzy/franka_msgs/doc/index.html
- https://github.com/robotiq/robotiq-ros

## 5. Existing simulation models reduce the need for new mechanical design

**Finding:** MuJoCo Menagerie and manipulation frameworks provide reusable robot and gripper models.

**Insight:** The project can investigate software-driven adaptability using existing grippers rather than designing new hardware.

**Potential gap:** Create a controlled benchmark that compares fixed, reactive adaptive and memory-aware execution using the same objects, initial conditions and trial budgets.

References:
- https://github.com/google-deepmind/mujoco_menagerie
- https://github.com/personalrobotics/mj_manipulator

## 6. Available feedback limits what the software can know

**Finding:** Depending on the gripper and driver, available signals may include position, velocity, effort command, motor current, object-detection status or other feedback. Not every gripper exposes the same signals.

**Insight:** The software must not assume access to tactile sensing or exact contact force. It must distinguish a command completing from an object being securely held.

**Potential gap:** Evaluate how much improvement is possible with realistic, limited feedback and identify which adaptation strategies remain useful when feedback is sparse.

References:
- https://github.com/robotiq/robotiq-ros
- https://control.ros.org/jazzy/doc/ros2_controllers/parallel_gripper_controller/doc/userdoc.html

## 7. Grasp outcome labels require care

**Finding:** A successful gripper action does not prove that the object was securely grasped, lifted or retained.

**Insight:** Command success, observed gripper state and task-level grasp outcome are different things.

**Potential gap:** Define a consistent outcome model with SUCCESS, FAILURE and UNKNOWN states. In simulation, use MuJoCo ground truth for evaluation only; do not expose evaluator-only information to the adaptive policy unless equivalent information would be available on hardware.

## 8. Experience transfer between grippers is not straightforward

**Finding:** Research explores transferring grasping policies across different hands and embodiments. However, different gripper geometries and actuation mechanisms make direct transfer of raw command values unreliable.

**Insight:** Experiences should preserve the context and meaning of the commands that produced them.

**Potential gap:** Investigate whether transferable context and outcome features can help another gripper choose a useful starting strategy, while each gripper maps that strategy to its own safe command space.

References:
- https://github.com/real-stanford/adagrasp
- https://adagrasp.cs.columbia.edu/
- https://github.com/ADVRHumanoids/ROSEndEffector2

## 9. Stored experience can become outdated

**Finding:** Contact conditions can change with surface friction, object variation, contamination, wear, temperature and mechanical changes. A previously successful parameter set may no longer be appropriate.

**Insight:** Memory retrieval should not assume that the most similar historical experience is always trustworthy or current.

**Potential gap:** Investigate confidence, recency, context mismatch and contradiction handling. Test whether the system can recognise when retrieved experience is no longer reliable and fall back to a safe baseline.

## 10. Memory must beat a strong non-memory baseline

**Finding:** Adaptive controllers can use current feedback without retaining experience between attempts. Persistent memory adds complexity and may not improve performance.

**Insight:** Comparing memory-aware control only against a weak fixed controller would overstate the value of memory.

**Potential gap:** Compare at least three systems under equal conditions:
1. Fixed controller with tuned parameters.
2. Reactive adaptive controller using current feedback only.
3. Memory-aware adaptive controller using current feedback and persistent experience.

Measure grasp success, slip/drop rate where observable, time per attempt, adaptation speed, performance on changed conditions, cross-gripper transfer and uncertainty across repeated trials.

## Preliminary research direction

The project should focus on **memory-driven adaptation of gripper execution**, not grasp-pose generation.

An external planner supplies a grasp target. This project investigates how an existing gripper executes that target, how execution feedback and outcomes are recorded, and whether relevant past experience improves later command selection.

## Priority research questions

1. Does persistent experience improve gripper execution beyond a well-tuned reactive adaptive controller?
2. Can relevant experience transfer between grippers when command semantics and mechanical capabilities differ?
3. Can the system identify when past experience is no longer applicable because operating conditions have changed?
4. How reliably can outcomes be assessed using only feedback available from the gripper and the surrounding robot system?

## Important limitations

- These are preliminary findings from an initial review, not a systematic literature review.
- Repository descriptions and papers must be inspected in detail before claiming that a feature is absent from an existing system.
- The research gaps are candidates to test, not proven novelties.
- Simulator ground truth must be separated from policy-visible feedback.
- No performance improvement should be claimed until controlled experiments are complete.

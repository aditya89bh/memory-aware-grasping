# Application architecture v0.1: common interface and conventional control

Status: Day 1 design specification; implementation review required
Scope: P06/P07, simulation only
Reference implementation: engineering/gripper-adapter-foundation at 6fc176f
Prerequisite: independently review PR #3 and its dependencies; do not merge solely because CI passes.

## Objectives and boundaries

Provide a capability-aware application contract, preserve device-specific physics, separate execution status from task outcome, enforce bounded command handling, and establish a strong deterministic baseline. Future adaptive and memory policies use the same interface and safety constraints. No memory, cross-gripper learning, arm planning, or physical safety certification in this phase.

## Architecture

Policy -> application interface -> device adapter -> existing command gateway -> ros2_control -> MuJoCo.
Application observations -> outcome classifier -> execution record.
Independent evaluator -> separate benchmark records, joined offline by trial ID only.
The policy must not subscribe to evaluator topics or import evaluator/physics modules. Namespace and tests are not access control; the domain_bridge prototype supports topics but not the full command path. Preserve and test the existing boundary; do not claim enforced isolation.

Reuse grasping_control and grasping_simulation. Python 3.12, ROS 2 Jazzy, dataclasses, typing.Protocol, YAML, rclpy, pytest. Preserve existing dependencies and pinned simulation versions. No new custom ROS action required for initial in-process application interface. Existing /gripper/command (control_msgs/action/ParallelGripperCommand) remains native execution path, /joint_states supplies policy observations. Use configurable names/namespaces, not hardcoded global endpoints for new components. One gripper per launch initially.

## A. Common interface

Use a structural Python Protocol for interchangeable implementations. Existing GripperAdapter and concrete adapters implement translation, not policy. Introduce a session facade binding one adapter, gateway client, capability profile and observation source. Async execution uses explicit operation handles/results; never block a ROS executor callback waiting for its own future.

Operations: get_capabilities, open, move, grasp, get_observations, hold, release, stop. Cancellation is an operation on an active command handle. Hold/stop are capability-gated, unavailable until verified. Open/release may share mechanics but have distinct intent; reject ordinary movement/open requests while in a retained-grasp state unless explicit release or authorized recovery. Grasp means attempt to grip, not guarantee success.

Proposed immutable records (names may be reconciled with existing classes):
- NativeParameter: value, unit, semantic quantity (e.g. actuator_tendon_force_limit, driver_torque_limit, joint_reference_speed). Do not compare or transfer incompatible quantities.
- GraspCommand: command_id, operation, aperture_m (where applicable), optional typed native speed/effort, timeout_s, gripper/profile identity. Optional parameters must resolve to explicit supported defaults before baseline dispatch; record resolved values and native command. No silent clipping or fallback.
- GripperCapabilities: reuse existing catalog; add operation support and translated ranges where justified. Capability is backend-specific, not merely model-specific.
- GripperObservation: reuse Reading and JointSample; include timestamp, clock domain, sample age, provenance, profile identity. Current statuses MEASURED/ESTIMATED; STALE/MISSING/INVALID/UNAVAILABLE cannot be treated as current. Estimated values are not exact. Validate field shape and finiteness.
- CommandResult: command_id, requested/resolved/native command, acceptance, terminal status, reached_goal/stalled flags where available, reason, timestamps, cancel requested/acknowledged, final observation and verified motion disposition (unknown allowed). No task success implied.
- GraspOutcome: trial_id, SUCCESS/FAILURE/UNKNOWN, reason, evidence references, observation window, classification rule version.
- GraspRecord: trial/command IDs, profile/config version, available task context, execution results, outcome, timing, retries. Diagnostic record only, no persistent retrieval or learning yet.

Simulation-specific limits from config/grippers.yaml:
| Quantity | Franka | Robotiq |
|---|---|---|
| Native position | 0..0.04 m per finger | 0..0.8 rad driver |
| Aperture | 0..0.08 m | calibrated 0..0.0854 m |
| Native speed | 0.005..0.1 m/s per finger | 0.1..1.5 rad/s driver |
| Native effort | 2..100 N tendon force limit | 0.5..5 N*m actuator torque limit |
| Default native speed | 0.05 m/s | 1.0 rad/s |
| Default native effort | 20 N | 5 N*m |

Trajectory/force_pid supports position/speed/effort; parallel_gripper/servo supports position only. Baseline comparisons use force_pid for both. These are simulation settings, not hardware-safe ratings. Speed is a reference ramp, not actual velocity limit. Effort is actuator limit, not pad force. Franka aperture = sum of finger positions; command half aperture to driven joint. Robotiq uses offline free-motion mapping, estimated in contact; no universal aperture speed conversion. Keep driver rad/s. Preserve native closing direction differences. Use existing calibration without runtime physics access. Explicitly reject unsupported quantities. No new motor-current or object-status emulation.

## B. Outcome classification

Separate command lifecycle (REJECTED, SUCCEEDED, ABORTED, CANCELED, TIMEOUT, UNKNOWN/communication loss) from physical task outcome. Preserve actual gateway result semantics and error codes, mapping without losing evidence.
- reached_goal: position within tolerance, not secure grasp.
- stalled: motion stopped before target, possibly contact, jam or mechanical stop. Empty Robotiq can stall. Never label stall alone success.
- SUCCESS only with task-relevant independent retention evidence over a declared window; FAILURE only with sufficient evidence of non-retention/drop or another defined physical failure; otherwise UNKNOWN.
- Timeout/rejection/cancel are execution events, not automatic physical failures.
- Missing/stale/contradictory evidence -> UNKNOWN with reason; no automatic success from absence of failure. Record evidence source, timestamp, validity, rule version.
- Policy sees only currently available joint positions, inferred aperture and command results. No reliable retention/slip evidence exists in current backend; many or all task outcomes will be UNKNOWN. Do not invent a sensor or force a binary label to enable learning.
- Independent evaluator uses object pose/displacement, contact/load and specified observation window for benchmark labels. Define thresholds before formal experiments, record separately; do not feed evaluator labels into policy records or memory. A future privileged-supervision arm would require separate explicit design.
- Same classifier and evidence availability across policies.

## C. Execution safety

Reuse adapter checks plus gateway authority. Validate finite numbers, dimensional semantics, required fields, profile/backend, joint names, ranges, and readiness. Resolve defaults before execution; unsupported commands rejected without motion. One active application command per gripper; no implicit preemption, reject busy or explicitly cancel and reconcile before next dispatch.

Proposed execution states: IDLE, VALIDATING, EXECUTING, HOLDING (only verified), CANCEL_PENDING, RECOVERY_REQUIRED. Terminal command statuses independent of session state. Use explicit readiness and fresh feedback before accepting new motion. Communication loss or unresolved cancellation enters recovery required, not IDLE.

Use monotonic wall-clock deadlines for acceptance, execution and cancel acknowledgment, with configurable finite positive budgets. Existing gateway execution_timeout remains authority; per-command client budget must not silently exceed it. If no per-goal timeout field exists, enforce shorter application deadlines and cancel; don't claim the gateway accepts per-goal timeout. ROS stamps use matching ROS clock; retain monotonic receive age to catch frozen simulation clock. Initial observation freshness ceiling 1 s from existing configuration; tighter policy limit configurable and justified. No cross-clock subtraction.

Timeout -> request cancel even if goal acceptance arrives late; reconcile goal terminal status and motion evidence; never allow a late response to be reported as on-time success. If stop/hold cannot be verified, report unknown motion/retention and inhibit new commands pending explicit recovery. Timers can run late under load; not hard real-time or safety-rated.

Cancellation must not intentionally open fingers. Hold means maintain validated effort/retention strategy; stop means cease commanded motion, not necessarily preserve grip; release is explicit opening. Current cancellation can relax grasp and mid-motion deactivation can leave movement active. Until backend-specific fixes and tests exist, advertise hold/stop guarantees as unsupported, report actual disposition, and do not label cancellation safe. Do not automatically deactivate the controller as an emergency stop. Safety policy for physical hardware requires separate risk assessment. Retain gateway bypass limitations in docs; no access-control claims. Test idle/mid-motion/loaded cancellation, late acceptance, inactive controller, stale feedback, repeated commands, shutdown and recovery. No automatic force escalation.

## D. Conventional controller

Deterministic configuration-based policy. Select a versioned profile by gripper/backend and declared object category; use a documented fallback for unknown category or reject if none. Object context only from declared task inputs/available observations, never hidden simulator properties. Profile specifies opening aperture, target closing aperture, native speed and effort, deadlines, observation window, retry budget, recovery action. Existing default values may seed profiles but are not tuned results.

Sequence: validate request and capabilities -> select profile -> open -> close/grasp -> observe/settle for declared bounded interval -> classify available outcome -> record -> explicit release when task requests it. Maintaining the last commanded target is not a verified hold operation; describe it as such. In current force_pid backend effort can build after stalled result. No unintended release/regrasp on UNKNOWN. Do not retry physical grasp unless task authorizes release/reposition and recovery is verified; default physical retries zero. Optional bounded retry of transient command errors only after readiness and disposition confirmed; same predetermined parameters, no adaptation. Apply equal retry/time budgets to later policies.

Tune profiles on separate development objects/scenarios, freeze version and selection rules before held-out tests. Initial defaults: Franka native speed 0.05 m/s, effort 20 N; Robotiq 1 rad/s, 5 N*m (existing config, not optimal). Use existing response benchmarks to explore valid speed/effort combinations and report retention, duration, effort usage and evaluator contact forces. Do not choose parameters from held-out results. Fixed profiles may vary by known category, same context given to competing policies. No online parameter changes, retrieval, or memory learning. Report null results honestly.

## E. ROS integration and validation

Keep Python contract in grasping_control, adapters on application side, gateway authoritative. Reuse existing ROS action; no custom interfaces unless a demonstrated interprocess requirement arises. Proposed module responsibilities: application contract/session, outcome classifier, conventional policy, execution record, config loader, application launch/entry point. Names subject to existing tree review; avoid duplicate validation logic. Use ROS executor async callbacks/futures and bounded waits. Record reproducible run metadata (commit, config hashes, backend, seed, trial ID). JSON/JSONL diagnostic output may be written outside policy inputs; no memory retrieval.

Acceptance:
1. Both force_pid grippers execute open/move/grasp via same application contract; servo backend rejects unsupported parameters.
2. Unit tests for dimensional semantics, invalid values, missing capabilities, mapping bounds, stale/invalid readings, protocol substitution.
3. Integration tests for both grippers, invalid commands/no movement through supported path, timeout/late acceptance/cancel/recovery, busy arbitration and explicit release.
4. Classifier truth-table tests: reached/stalled alone -> UNKNOWN; valid independent retention evidence -> SUCCESS/FAILURE; missing/contradictory evidence -> UNKNOWN. No ground-truth leakage.
5. Deterministic profile selection and repeatability; fixed parameters, no historical retrieval; evaluator results separate. Tune and freeze profiles with documented split, run preliminary baseline on existing test objects, distinguish smoke tests from final experiments.
6. Hold/stop only advertised if validated, otherwise explicit unsupported. Unresolved deactivation and cancellation behavior remains a blocker for claims of safe physical operation, not necessarily simulation-only baseline.
7. Existing tests/regression baselines pass; CI green at reviewed head; document deviations, skips, actual results and reproduction commands.
8. One meaningful task per commit, preserve human Git identity and required third-party licences, no AI co-author/PR footers. No merge without review.

## F. Decisions and deferred scope

Accepted Day 1 principles: aperture in metres; native speed/effort; capability-aware adapters; structured records; explicit unknown outcomes; independent safety gateway; deterministic tuned conventional baseline.
Additional design choices in this specification: in-process protocol first, no custom action, single active command, zero default physical retries, separate offline evaluator records, force_pid comparison backend, explicit unsupported hold/stop until verified. Review these before implementation.
Deferred: physical calibration, hardware safety certification, exact Robotiq contact geometry/speed, complete DDS isolation, memory schema/retrieval, adaptive policy, cross-gripper transfer, final benchmark thresholds and arm integration. Current source inspection is not independent test execution or comprehensive PR audit.

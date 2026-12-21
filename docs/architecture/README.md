# Architecture

Architecture specifications for the framework. These are supplied by the
research and architecture workstream and are authoritative for implementation.

- [0005-memory-aware-grasp-controller.md](0005-memory-aware-grasp-controller.md):
  the memory-aware grasp controller.
- [0006-software-only-simulation-supervised-memory.md](0006-software-only-simulation-supervised-memory.md):
  software-only scope and simulation-supervised experience memory,
  assignments 05E–05F.

Results records of engineering work on the architecture (not
specifications):

- [adapter-foundation-results.md](adapter-foundation-results.md): gripper
  capability profiles and adapters, assignment 03A (internal and
  replaceable; not the common gripper interface).
- [conventional-controller-results.md](conventional-controller-results.md):
  common gripper interface, gripper session, outcome classification and the
  conventional baseline controller with its tuning, assignment 03B
  (simulation only; preliminary tuning).
- [experimental-infrastructure-results.md](experimental-infrastructure-results.md):
  timing fixes, hold and stop blockers, sensing audit, object library and
  splits, and retention through ROS 2, assignment 03C.
- [experimental-methodology-hardening-results.md](experimental-methodology-hardening-results.md):
  retention criterion v2, anchored support and scenario v2, headless
  against ROS 2, an unsupported experimental stop prototype and
  observation reliability, assignment 03D.
- [adaptive-sensing-foundation-results.md](adaptive-sensing-foundation-results.md):
  observation validity, experimental sensing prototypes, contact, slip and
  retention evidence benchmarks, mid-grasp effort and speed adjustment,
  CI reliability, and a recommended minimum sensing configuration,
  assignment 04A.
- [adaptive-controller-results.md](adaptive-controller-results.md):
  production sensing, in-grasp effort-limit adjustment, the bounded
  rule-based adaptive controller, its tuning, development comparison,
  preliminary validation and demo, assignment 04B.
- [experience-memory-foundation-results.md](experience-memory-foundation-results.md):
  the versioned experience schema, conversion from application records,
  the SQLite store, explainable structured retrieval and optional
  recording, with no influence on grasp decisions, assignment 04C.
- [integration-branch-stabilisation-results.md](integration-branch-stabilisation-results.md):
  integrity of the integration branch, the root cause and fix of the
  adaptive launch test failure, regression and CI results, assignment 04E.
- [memory-aware-controller-results.md](memory-aware-controller-results.md):
  confirmation contract, as-of retrieval, structured similarity,
  eligibility, medoid selection, negative evidence, constraints, the
  optional memory-aware controller with audited decisions and ROS 2
  policy selection, with deterministic fallback to the frozen adaptive
  controller; no comparative experiment (no approved confirmation
  source), assignment 05A.
- [outcome-confirmation-and-experimental-readiness-results.md](outcome-confirmation-and-experimental-readiness-results.md):
  outcome sensing investigation and an experimental bench laser
  mechanism (development-validated, not approved), the operator pilot
  (awaiting annotation), collection, freeze, benchmark, comparator,
  pairing and analysis readiness (pipeline-checked, not run), and the CI
  launch-test root cause and fixes, assignment 05B.
- [outcome-sensing-investigation.md](outcome-sensing-investigation.md):
  sensing requirements, optical and load sensing, the recommendation,
  the prototype, criterion, validation and operator pilot, assignment 05B.
- [ci-launch-test-root-cause.md](ci-launch-test-root-cause.md): the
  intermittent CI launch-test failures (CPU starvation of the simulator's
  services), the fixes and the regression, assignment 05B.
- [experience-collection-and-validation-results.md](experience-collection-and-validation-results.md):
  sensor validation, integration and experience collection; stopped at
  the sensor authorisation gate, assignment 05C.
- [closing-axis-observability-investigation.md](closing-axis-observability-investigation.md)
  and [closing-axis-observability-results.md](closing-axis-observability-results.md):
  closing-axis observability feasibility, prototype and checks,
  assignment 05D.
- [software-only-scope-correction.md](software-only-scope-correction.md)
  and [simulation-supervised-memory-results.md](simulation-supervised-memory-results.md):
  the software-only scope correction, the 600-trial simulation-supervised
  history, selection 1.0.0 and memory activation, assignments 05E–05F.
- [comparative-evaluation-06A.md](comparative-evaluation-06A.md): the
  paired comparison of the conventional, adaptive, matched fixed-effort
  and memory-aware policies on E1 and E2, assignment 06A.
- [memory-decision-authority.md](memory-decision-authority.md): the
  evidence-quality rule `evidence-quality/1`, the holding-effort
  evidence audit, selection configuration 2.0.0 (separate initial and
  holding-effort bounds; holding effort disabled) and memory authority
  over both efforts in the controller, assignment 06B.
- [memory-decision-authority-results.md](memory-decision-authority-results.md):
  the decision and safety tests, the development experiment D06B and
  the decision analysis (a negative result), assignment 06B; then the
  holding-effort factorial, adaptive controller 1.1.0, selection 3.0.0
  with memory-selected holding effort and the D06C development
  evaluation (sections 9 to 11).

Experimental protocols (declared before any run; not results):

- [memory-aware-experimental-protocol.md](memory-aware-experimental-protocol.md):
  the paired comparison of the conventional, adaptive and memory-aware
  policies and a matched fixed-parameter comparator, history and
  confirmation rules, leakage rules, and the investigation of autonomous
  outcome confirmation sources, assignment 05A (not run; awaiting
  approval and a confirmation source).

Proposals awaiting a decision (not specifications):

- [gripper-sensing-feasibility.md](gripper-sensing-feasibility.md): which
  gripper sensing could be simulated realistically, assignment 03C.

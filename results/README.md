# Results

Outputs of reproducible experiment runs. Each result set must reference the
experiment configuration, code revision and environment that produced it.

- `conventional_baseline_tuning/`: tuning and held-out results of the
  conventional baseline (assignment 03B), reproduced by
  `benchmarks/conventional_baseline_tuning/compare.py`.
- `ros_retention/development_validation/`: retention of the frozen
  conventional baseline through ROS 2 and headless, for the development and
  validation splits of scenario set v1 (assignment 03C). Provenance in its
  README.
- `adaptive_grasping/`: the adaptive controller benchmark (assignment 04B):
  `tuning/` (predeclared bounded search on development scenarios),
  `development/` (conventional comparator, adaptive run 3 and their
  comparison; invalidated runs 1 and 2 kept with `INVALIDATED.md`) and
  `validation/` (both policies, once, after the freeze). Reproduced by
  `benchmarks/adaptive_grasping/`; see
  `docs/architecture/adaptive-controller-results.md`.
- `experience_memory/recording_run/`: a benchmark run recorded into an
  experience store (assignment 04C), its SQL dump and an inspection
  summary; see `docs/architecture/experience-memory-foundation-results.md`.
- `outcome_sensing/`: assignment 05B, experimental and not an approved
  confirmation source.
  - `optical_geometry.json`: the bench laser geometry study (C02).
  - `validation/`: the bounded development-only validation of the bench
    laser criterion (C08).
  - `operator_pilot/`: the operator-confirmation pilot package and its
    sealed files, awaiting annotation (C09).
  - See `docs/architecture/outcome-sensing-investigation.md`.
- `experience_collection/pipeline_check/` and
  `memory_aware_experiment/pipeline_check/`: four collection trials and two
  paired trials per gripper (05B C21). They check the pipeline and are not
  evidence.
- `memory_aware_experiment/plan/`: the E1 and E2 pairing plans (05B C16);
  not run.
- See `docs/architecture/outcome-confirmation-and-experimental-readiness-results.md`.

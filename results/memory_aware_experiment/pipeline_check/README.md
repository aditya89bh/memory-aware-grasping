# Pipeline check: the four paired policies on two trials (05B C21)

**A pipeline check, not evidence, and not a comparison.** Two development
trials per gripper exercise the paired, isolated experiment end to end:

1. a frozen history;
2. the matched choice;
3. the four policies, each in its own launch;
4. per-policy evaluation databases;
5. the history check after each group;
6. the analysis.

The comparative experiment (E1, E2) is not approved, and nothing here
measures a policy's performance.

    experiment.py run --condition E1 --gripper <g> \
        --history <g>=results/experience_collection/pipeline_check/<g>/experience.sqlite \
        --output results/memory_aware_experiment/pipeline_check --pipeline-check 2
    analyse.py results/memory_aware_experiment/pipeline_check/E1/<g> \
        --output .../E1/<g>/analysis.json

**What it shows**

- All 2 planned pairs per gripper are complete. The history hash was
  unchanged after every group and at the end.
- The matched comparator chose the frozen baseline (Franka 20 N, Robotiq
  2.5 N*m). No grid value has a confirmed success, so the tie rule picks
  the value closest to the baseline.
- The memory-aware policy fell back on every trial:
  - reason: `insufficient evidence: 0 independent confirmed successful
    trial(s) passed every gate`;
  - each decision is logged in `memory_decisions.jsonl`;
  - each decision is stored and linked to its execution in the policy's
    `evaluation.sqlite` (`memory_decisions`, `decision_executions`).
- The check found one defect, fixed in the same commit:
  - the first run reported `decision not linked: unknown decision`;
  - the benchmark wrote decisions only to the JSONL log, while the
    execution link is made in the evaluation database;
  - the benchmark now also stores each decision in the run's evaluation
    database before it is used.
- The runs here are after the fix. They ran from a working tree holding
  that uncommitted fix, on top of `9d865be`. The fix is committed
  together with these files.

The evaluator classified every trial of every policy `retained`. With 2
trials, all with fallbacks, that says nothing about any policy.

`launch.log` is gzipped.

# Matched fixed comparator from the frozen development histories (05F C15)

The matched fixed-parameter comparator (`adaptive-matched-fixed-comparator/1`,
`grasping_control/memory/matched.py`) gives the adaptive controller one
initial effort per gripper. That effort is chosen once from the same frozen
history the memory-aware arm reads, and is used for every evaluation trial
of that gripper, with no object or environment context. The rule was
declared in 05B, before any evaluation:

- **candidates:** the gripper's collection grid (Franka 16/18/20/22/24 N,
  Robotiq 2.0/2.25/2.5/2.75/3.0 N·m);
- **score:** successes ÷ all stored history experiences at that value.
  Unknown, invalid, failed and indirect experiences all count in the
  denominator;
- **tie-break:** within 1e-12, the value closest to the frozen baseline,
  then the lower value.

Under the simulation-supervised policy (`memory-eligibility/2+sim-supervised`,
ADR 0006), a success is counted exactly as the memory-aware arm counts one:
a confirmed success, or a valid offline supervisory label of success. This is
the only change from 05B. The rule, the denominator and the tie-break are
unchanged, and confirmed and supervised successes are recorded separately.
The record's `rule` string still reads "confirmed-success share". Its
`evidence` field names the supervised counting.

`experiment.py run --eligibility-policy …` computes this choice before the
first trial, writes it to `matched_choice.json` and checks it after every
launch group. `matched_choice.json` in this directory holds both evidence
modes for both grippers, computed from the frozen histories.

## Parameters (E1 and E2 under the supervised policy)

| Gripper | History SHA-256 | Effort | Baseline | Shares by grid value |
|---|---|---:|---:|---|
| Franka Hand | `bd0bae439196ff0b…` | **22 N** | 20 N | 16: 59/60 · 18: 57/59 · 20: 57/59 · 22: 59/59 · 24: 58/58 |
| Robotiq 2F-85 | `96e0fff4f5f4439d…` | **2.5 N·m** | 2.5 N·m | 2.0: 52/60 · 2.25: 52/60 · 2.5: 52/60 · 2.75: 52/60 · 3.0: 51/60 |

With confirmed evidence only (policy 1), every share is 0 and the tie rule
selects the baseline for both grippers (20 N and 2.5 N·m).

## Justification and caveats

- **Franka: 22 N.** 22 N and 24 N tie at a share of 1.0, and 22 N is closer to
  the baseline. 20 N scores lower (57/59) only because its two shortfalls are
  invalid evaluations, which count in the denominator as non-successes. Both are
  non-physical simulations on the 50 g cylinder `cyl_s040_h060_m0050_f050`. The only
  genuine supervised failures are one each at 16 N and 18 N, both on the
  heavy box under 10 N. The comparator therefore moves away from the baseline
  partly because of how invalid evaluations fall. The 05B rule was applied
  unchanged and not adjusted after seeing this.
- **Robotiq: 2.5 N·m.** Four values tie at 52/60, and the baseline wins the
  tie. Failures are object-level (C10). No single effort in the band changes
  the success share materially.
- The comparator matches the memory-aware arm in information, using the same
  frozen history and the same evidence counting, and differs in context: it
  sees no object or environment. On these histories, the memory-aware arm
  recommends the baseline for most Franka tasks (readiness C13). The
  comparator applies 22 N to every Franka task. In E1, the two arms will
  therefore differ mainly by the fixed 2 N offset on Franka. On Robotiq they
  will be nearly identical: memory changes 1 of 60 decisions, and falls back
  to the same baseline that the comparator selects.

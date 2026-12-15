# Closing-axis observability: results (05D)

Branch `engineering/closing-axis-observability`, from
`engineering/experience-collection-and-validation` at `6d51afa`. The
detail of every step is in
[closing-axis-observability-investigation.md](closing-axis-observability-investigation.md),
cited as "investigation §n".

**Status.**
- This was a feasibility investigation, a minimal experimental prototype,
  development-only functional checks, and a **declared, unrun** protocol.
- No sensor is authorised.
- No formal validation, experience collection, E1 or E2 run was made.
- Criterion v2, the frozen controllers, the gripper models and every
  historical result are unchanged.
- All results are simulated. **No claim is made about physical hardware
  accuracy or grasping performance.**

## 1. Rotation treatment (C01)

- **Criterion v2 is unchanged.** Retention means the object's **centre**
  moves at most 5 mm (three axes combined) in every phase, and no phase
  moves it more than 50 mm.
- **Rotation is not a failure criterion.** A rotated object whose centre
  stayed within the tolerance is `retained`.
- **Rotation is recorded separately** as a diagnostic: the tilt about the
  closing axis, taken from two bottom beams, with its flat-face
  assumption stated.
- The evaluator's offline orientation explains results only. It never
  reaches a monitor, a confirmation or the memory.
- **Orientation-sensitive success** (for example, placing upright) is out
  of scope. It would need its own task-declared criterion.

## 2. Observability requirements (C02)

**Combined bounds.** A confirmation must bound the centre's combined
displacement, not each axis separately:
- per bin, `U = sqrt(Σ max(|lo|, |hi|)²)` and `L = sqrt(Σ dist(0, [lo, hi])²)`;
- success only if `U ≤ 5 mm` throughout, on every axis;
- failure if `L > 5 mm` persistently;
- `unknown` otherwise.

For example, 4 mm on each axis passes every per-axis check but is 6.9 mm
combined.

**Surface versus centre.** A beam measures a surface point. It bounds the
centre only where the geometry makes it do so:
- a symmetric pair of opposite faces: the half-difference is the centre
  motion, and the half-sum widens the bound;
- a pair of points on one face, which bounds the centre to first order in
  rotation.

**Unknown.** Every quantity that is not established gives `unknown`:
missing, delayed, out-of-range or miscalibrated data, an unbounded axis,
or a bound that straddles the tolerance.

## 3. Feasibility findings (C03 to C05)

### Joint positions (C03, investigation §3)

**Franka.**
- The closing-axis failure (05C's four false successes) is the clamp
  being **back-driven open**. Both fingers move together, so the aperture
  changes by about twice the object's displacement: +39.6 to +60.1 mm in
  the checks, and 85.5 to 95.5 mm in all fifteen 05C `closing_40n`
  records.
- Asymmetry is below 0.4 mm and the common mode at most 0.18 mm.
- At 20 N, the object moved only 0.12 to 0.31 mm.

**Robotiq.**
- The linkage did not back-drive (at most 0.55 mm at 40 N).
- The observed driver joint cannot separate the fingers. The followers
  pivot antisymmetrically.

**Conclusion.** Joints are supplementary only. They can downgrade a
success to `unknown` (the clamp changed, or the fingers closed onto
nothing), but they never establish a success or a failure.

### Break-beams (C04, investigation §4)

Break-beams are **not recommended**:
- A clear pair bounds the closing axis only by its 5 mm offset, so under
  the combined bound it can never support a success.
- Placement needs the declared width, and the shape at the beam height
  for curved objects.
- At exactly 5 mm the beams tripped on only 3 of 10 poses. The sphere
  never tripped, and the Robotiq beams never tripped.
- A clear beam is also what a dead emitter gives.
- A light curtain observes what a laser pair observes, at 1 mm resolution
  instead of 0.01 mm.

### An additional laser (C05, investigation §5)

- **A closing-axis laser pair below the Franka fingertips** (plane at
  133.8 mm, 3 mm below the fingers' lowest point, 120 mm either side):
  - it saw all 15 Franka development objects, with 9.8 to 24.8 mm
    exposed;
  - it is exact for translation, and cross-talk cancels;
  - its error was at most 0.31 mm while the object was held.
- **An oblique single laser** sees only one direction on flat faces.
- **A mirrored bottom beam** (10 mm across the closing plane) observes
  the tilt about the closing axis.
- **Robotiq**: no plane is clear. The pads sweep below 11 of 15 objects,
  and finger-mounted lasers are contaminated by the pivoting at the
  millimetre level.

## 4. Comparison and recommendation (C05)

| | (1) optics + joints | (2) + break-beams | (3) + one laser | **(4) minimal hybrid** |
|---|---|---|---|---|
| Franka closing axis | abstain only | 5 mm bound, no success | one surface, up to 3.2 mm cross-talk | **measured, ≤ 0.3 mm** |
| Robotiq closing axis | no | no | no | **no (limitation)** |
| tilt about the closing axis | ambiguous | ambiguous | ambiguous | observed (diagnostic) |
| declared dimensions | none | width, shape | none | none |

**Recommended: (4).** It consists of:
- the 05B lasers;
- a **Franka closing-axis low pair**;
- a **mirrored bottom beam on both grippers**;
- joints as supplementary evidence only.

It is the only candidate that measures the closing axis directly without
object dimensions, and it uses the same sensor class and calibration
procedure as 05B.

**Robotiq limitation.** The Robotiq closing axis cannot be observed on
this bench. Every Robotiq success is therefore `unknown`. That the
simulated linkage does not back-drive is a property of the model, not an
observation.

**Qualification from C09.** Investigation §5.5 says the mirrored beam
"corrects" the vertical estimate under tilt. That holds only to first
order. C09 shows the second-order terms matter at around 20 degrees and
above, so monitor 0.2 widens the bound with the observed tilt instead
(section 7).

## 5. Prototype architecture (C06, C07)

**Sensors: `closing-axis-bench/0.1`** (`grasping_simulation.closing_axis_sensors`)
- Calibration `closing-axis-bench-calibration/1`.
- Beams: Franka `closing_low_pos` and `closing_low_neg`, and
  `laser_bottom_mirror` on both grippers.
- Same sensor model as 05B (`laser-displacement-model/1`):
  - range 50 to 150 mm;
  - noise 0.05 mm σ, resolution 0.01 mm, linearity 0.1 mm;
  - reported uncertainty 0.076 mm (1σ);
  - 100 Hz, 5 ms latency, 0.5 % dropout;
  - validity states for no return and out of range.
- Records use `independent-sensor-observation/1` and are produced from
  rays only, never from simulator state.
- **Disabled by default.** The scene flag `closing_sensors` requires
  `bench_sensors`, and the 05B scene is byte-identical without it.
- The 05B two-beam code is untouched.
- **Headless only.** No ROS 2 node publishes these beams yet.

**Monitor: `closing-axis-retention/0.2`** (`grasping_control.experimental.outcome.closing_axis`)
- Separately versioned, and **not authorised**: it writes no memory and
  makes no confirmation.
- Keeps the v2 objective. It sees only the bench observations, task
  events and, optionally, the application's aperture.
- Per sensor: a reference on the support before the grasp, and checks for
  missing data, calibration mismatch and coverage gaps.
- Per axis and 10 ms bin, an interval with a 3σ guard:
  - **vertical**: [min, max] of the bottom pair;
  - **free**: the side beam;
  - **closing**: the pair's half-difference, widened by the half-sum.
- **Rotation (0.2)**: the observed tilt widens the vertical and free
  intervals by `2 r sin(θ/2)`, with `r ≤ 50 mm` (the bench envelope).
- **Obstruction (0.2)**: pair references that disagree by more than
  6 mm mean the trial can never be a success.
- A 05B-type beam leaving its path is failure evidence. A pair beam
  leaving its path only unbounds the closing axis.
- Rotation and joints appear under `diagnostic_only`.

## 6. Development results (C08, C09)

These are design checks, declared before they were run, with every
result kept. Labels come from offline criterion v2 computed from
simulator poses; no monitor saw them. Each table shows the trials v2
labelled retained and the trials it labelled failure.

**C08: closing-axis observability** (304 trials: both grippers, 15
objects, closing ±10/±30/±50 N, combined loads, loss, empty closure;
investigation §6).

| monitor | Franka retained | Franka failure | Robotiq retained | Robotiq failure |
|---|---|---|---|---|
| candidate 0.1 | 74/74 success | 76/76 failure | 100 unknown | 30/30 failure |
| candidate 0.2 | 73 success, 1 unknown | 75 failure, 1 unknown | 100 unknown | 30/30 failure |
| 05B/05C `bench-laser-retention/1` | 74 success | 72 failure, **3 success**, 1 unknown | 100 success | 30 failure |

- **05C's false-success mechanism was reproduced**: three Franka objects
  were pushed 12 to 17 mm along the closing axis and confirmed by the 05B
  monitor. The candidate's pair **closes it**.
- Twenty Robotiq trials (two objects ejected at the grasp by the headless
  hold approximation) have no v2 reference and are reported separately.

**C09: rotation and faults** (170 trials; investigation §7).

| monitor | Franka retained | Franka failure | Robotiq retained | Robotiq failure |
|---|---|---|---|---|
| candidate 0.1 | 36 success, 26 unknown, **1 failure** | 52 failure, 5 unknown | 40 unknown | 10 failure |
| candidate 0.2 | 17 success, 46 unknown | 51 failure, 6 unknown | 40 unknown | 10 failure |

**Findings from C09.**
- **No false success** in any check, with either version.
- Every missing, delayed, interrupted or miscalibrated beam abstained.
  A frozen beam and a physically obstructed beam stayed conservative.
- **Rotation misled 0.1 once.** `cylinder_d70` was tilted 29° while its
  centre moved 4.2 mm, and 0.1 reported a lower bound of 6.5 mm: a false
  failure, which is the mechanism of 05C's four tilt false failures.
  Monitor 0.2 makes this trial `unknown`.
- 0.1 also confirmed successes from obstructed beams. These were true
  successes, but the data were inconsistent; 0.2 refuses them.

**Cost of 0.2.**
- Tilts of 2.6° or more can no longer be confirmed.
- The tilt's own noise adds about 0.8 mm to every bound. The largest
  confirmed bound is 4.86 mm, against a tolerance of 5 mm.
- Two v2 failures with large rotation or combined motion became
  `unknown`.

## 7. Blind spots and rotation ambiguity

**Unobservable.**
- **The Robotiq closing axis.** No Robotiq success can be confirmed.
- **Tilt about the free axis, and yaw.** Neither is observed, so neither
  is corrected. They bias the pair's midpoint by 1.1 to 1.3 mm per 5° and
  the side beam by a comparable amount. In these checks the applied
  torque turned objects by at most 0.2°, so this blind spot was **not
  exercised by physics**.

**Assumptions.**
- The bench envelope: every object lies within 50 mm of its centre (the
  largest development object reaches 46.1 mm).
- The tilt reading assumes a flat bottom face under the two beams. A
  curved bottom under-reports tilt.
- The pair assumes the part below the fingertips is symmetric about the
  centre, which holds for every development object.

**Untested.**
- Displacements between **2.3 and 6.9 mm** were not produced by physics.
  The tolerance region is exercised only by unit tests. The protocol's
  design pilot targets this band.

**Rotation ambiguity.** Rotation can mislead a surface-based estimate in
both directions, by the second-order terms `h(1/cos θ − 1)` and
`z sin θ`. Monitor 0.2 bounds this for the observed axis using the
envelope assumption. For the two unobserved axes it remains a risk,
which only the formal validation and an owner decision can settle.

## 8. Protocol (C10)

`closing-axis-validation/1` is **declared, not run**.

**Content**
- 570 natural trials: 15 development objects × 19 loads × 2 grippers.
  The loads are free, vertical, free-axis, closing (from a sensing-off
  design pilot), combined, rotation, and rotation with translation.
- 6 empty closures, 12 occluder runs, and 8 offline faults. Fault runs
  are identified separately.
- Gates G1 to G6.
- Handling declared for reference-invalid trials (excluded and listed),
  `unknown` (never correct, never a false success) and per-object
  correlation.
- Exact 95 % intervals per gripper, per object and per load family.

**Frozen hashes**

| item | sha256 |
|---|---|
| protocol | `bf037dd3ec423fd267a7b860c28f378970ec6b923438cc1864dbafd707d99f29` |
| monitor parameters | `74ad50e0f5b625ac7cea22754c1642cfb002278d755a0d796fd58350723857de` |
| sensor set and calibration | `83371f8db60838e772f26d5aae36c56c9d8d103f754a18bc6344ca8885042930` |
| criterion v2 | `373642f2d8161988c439626a301c9230fb810fc4468c21139d4e9b9c5bf07d4c` |
| gates | `70bf37dd18f76b90528b7ef19ac5db12a438e7906bd88271a7235feb40770b00` |
| analysis rules | `346f4aae63e27778184e876d3c2672c0970bde094f3cd7dd40fa0fcdd1523979` |

`protocol.py --check` and `test_closing_axis_protocol` fail on any drift
from these values.

**Expected before any run.**
- The Robotiq fails G4 by design.
- The Franka G4 margin is narrow.

## 9. Regression and CI (C11)

**Local.**
- `scripts/check.sh --ros` passed: lint, types, 77 repository tests, and
  50 + 124 colcon tests, including the ROS 2 integration,
  observation-boundary and evaluator-isolation tests.
- The repeated launch step passed 24 of 24 tests three times.
- The new test, `test_closing_axis_protocol`, passes.

**Unchanged.** Frozen-baseline reproducibility is unaffected: no
controller, configuration or model changed, and the candidate sensing is
off by default. Recorded check rows are reproduced exactly.

**GitHub CI.**
- C05 and C09 passed.
- C07, C08 and C10 failed in timing-sensitive ROS 2 launch tests of the
  unchanged gripper-control path: `test_hold_ros`,
  `test_cancellation_recovery_ros` and `test_command_rejection_ros`.
  These ran concurrently on loaded runners.
- The same family failed on the base commit 6d51afa and passed on its
  re-run.
- This is **pre-existing flakiness, reported and not fixed**: fixing it
  would touch frozen controller behaviour or its tests. CI re-runs are
  refused from this environment.

## 10. Commit-to-task mapping

| task | commit | content |
|---|---|---|
| C01 | `699e50c` | retention, translation and rotation |
| C02 | `a0af414` | observability requirements |
| C03 | `95ff198` | feasibility harness; joint-position findings |
| C04 | `fbfcd12` | break-beam findings |
| C05 | `0fcb82b` | additional laser, comparison, recommendation |
| C06 | `7df1a4a` | experimental sensor set (disabled by default) |
| C07 | `bc6813b` | candidate monitor 0.1 |
| C08 | `a58c288` | observability checks |
| C09 | `92baa7b` | rotation and fault checks; monitor 0.2 |
| C10 | `c99152e` | protocol declaration |
| C11 | `be7b22b` | regression test and record |
| C12 | this commit | this document |

There are twelve commits, one task each. Nothing was skipped or combined.
Within C09, the monitor revision to 0.2 is an addition made in response
to that task's findings; the 0.1 results are kept.

## 11. Decisions required before formal validation

1. **The sensing design**: approve configuration (4) and monitor 0.2, or
   change them, which needs a new protocol version.
2. **The Robotiq closing axis**:
   - accept it as unobserved, so that every Robotiq success is unknown and
     G4 fails for the Robotiq;
   - investigate another modality (camera or tactile);
   - or exclude the Robotiq from confirmation-based collection.
3. **Rotation**:
   - whether the 50 mm envelope assumption and the loss of confirmations
     at tilts of 2.6° or more are acceptable;
   - whether tilt about the free axis and yaw need a sensor.
4. **A ROS 2 bench node** for the candidate beams, as a separate, reviewed
   task. This is a precondition of the protocol.
5. **Run approval**: approve the design pilot, then the formal run of
   `closing-axis-validation/1`.
6. **CI flakiness**: whether to schedule a task on the timing-sensitive
   launch tests, which predate 05D.

Experience collection, E1 and E2, and the merge into `main` remain
blocked.

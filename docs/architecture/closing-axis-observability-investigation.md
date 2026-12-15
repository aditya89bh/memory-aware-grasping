# Closing-axis observability investigation

Engineering assignment 05D. Branch `engineering/closing-axis-observability`,
from `engineering/experience-collection-and-validation` at `6d51afa`.

05C found two systematic errors in the bench laser confirmation among 279
reference-valid development trials
([results](experience-collection-and-validation-results.md), section C05):

- **4 false successes** (Franka, 40 N closing-axis push): the objects slid
  10 to 21 mm along the closing axis, which neither bench beam observes.
- **4 false failures** (Franka, 0.25 N m tilt): the objects rotated and
  the off-axis bottom beam read the rotation as a drop; their centres
  moved at most 4.3 mm.

This page defines how rotation is treated and what must be observable,
then investigates joint positions, break-beams and an additional laser as
ways to close the closing-axis gap. It is a design investigation: it uses
geometry, the simulated mechanisms and separately declared development
cases. **05C results are used only to explain a mechanism, never as fresh
evidence and never to choose a threshold.** Nothing here authorises a
sensor or a monitor.

## 1. Retention, translation and rotation (C01)

### 1.1 Criterion v2 is unchanged

Retention criterion v2 (`grasping_simulation/evaluation.py`,
`RetentionCriteriaV2`, introduced in 03D) stays the reference criterion,
with its thresholds and phases unchanged. It defines four phase
displacements, each the **Euclidean norm of the change of the object's
centre position** between the phase's endpoints, in the world frame (the
gripper is fixed to the world):

| Phase displacement | From | To | Tolerance | Lost above |
|---|---|---|---|---|
| grasp | rest on the support | held, support in place | 5 mm | 50 mm |
| support removal | held | just before the load | 5 mm | 50 mm |
| load | start of the load window | end of the load window | 5 mm | 50 mm |
| post-load | start of the load | 0.5 s after the load | 5 mm | 50 mm |

Preconditions (trial invalid otherwise, `invalid_placement`): placement
error at most 1 mm, placement tilt at most 2 degrees, rest motion at most
0.5 mm. Physical validity (`invalid_evaluation`): object speed at most
2.5 m/s during the grasp, joint excursion at most 10 % of the range, load
window at least 95 % covered.

No criterion v3 is introduced. All historical results (03D to 05C) keep
their v2 labels and are not reclassified.

### 1.2 Four distinct quantities

| Quantity | Definition | Role under v2 |
|---|---|---|
| **object retention** | the object is still between the fingers, i.e. not lost (no phase displacement above 50 mm) | necessary for `retained` |
| **translational displacement** | the norm of the centre's position change in a phase: **all three axes combined** | the criterion: at most 5 mm in every phase |
| **object rotation** | the change of the object's orientation (angle of the relative rotation) | **not a criterion**: a rotated object whose centre stayed within 5 mm is `retained` |
| **orientation-sensitive task success** | whether a rotated object is still usable for a downstream task (insertion, placing upright) | **out of scope**: it depends on a task, which v2 does not declare |

Rotation matters to v2 only twice: as the placement-tilt precondition (an
object tilted before the grasp invalidates the trial; this is a check of
the test set-up, not of the grasp) and indirectly, because the centre of
a rotating object can translate.

### 1.3 Rotation is a diagnostic, not a failure

- **Rotation alone is never a grasp failure.** A monitor may not report
  `failure` because an object rotated, however much. It may report
  `failure` only on evidence that the *centre* left the tolerance or the
  object was lost.
- **Rotation is recorded separately**, as a diagnostic, where a sensor
  legitimately observes it (two surfaces of the object moving differently,
  section 2.4). The diagnostic carries its own uncertainty and never
  enters the retention verdict, the outcome confirmation or the
  experience memory.
- **Offline, the evaluator's orientation** (simulator ground truth) may
  be used to explain results, for example to show that a disagreement was
  a rotation. It is never an input to a monitor, a confirmation or the
  memory, as for every other evaluator quantity.
- **Rotation can mislead a displacement estimate.** A beam that reads
  one point of a surface measures that surface point, not the centre: a
  rotation moves the surface point while the centre stays (05C's false
  failures). A monitor must therefore treat a surface displacement as a
  *bound* on the centre displacement only where the geometry makes it
  one, and return `unknown` where a rotation makes the two
  indistinguishable (section 2).
- **Orientation-sensitive success**, if a future task needs it, would be
  a separate, task-declared criterion with its own versioning. It is not
  defined here.

### 1.4 What this means for the 05C errors

| 05C error | Mechanism | Treatment under 1.3 |
|---|---|---|
| 4 false successes (closing 40 N) | centre translated 10 to 21 mm along the closing axis; no beam observes that axis | a real v2 failure the monitor missed: an **observability gap** to close or to make the monitor abstain on (sections 2 to 5) |
| 4 false failures (tilt 0.25 N m) | object rotated; the off-axis bottom beam's surface point dropped 9 to 16 mm while the centre moved at most 4.3 mm | a **surface-versus-centre ambiguity**: rotation is not a failure, so the monitor should have abstained or bounded the centre; conservative (no unsafe confirmation) |

## 2. Observability requirements (C02)

05B section 1 stated the sensing requirements (5 mm task tolerance,
uncertainty at most 0.5 mm, at least 50 Hz, latency at most 50 ms, no
coverage gap over 0.1 s, a reference on the support before the grasp).
They stand. This section adds what 05C showed was missing: the axes must
be combined, and a surface is not a centre.

### 2.1 Quantities a confirmation must establish

For every phase from the reference to the end of the post-load period:

| Quantity | Needed for | Established by |
|---|---|---|
| vertical displacement of the centre | v2 phase norms | bottom beam (05B) |
| free-axis displacement of the centre | v2 phase norms | side beam (05B) |
| **closing-axis displacement of the centre** | v2 phase norms | **nothing in the 05B bench** |
| object loss (presence turning to absence) | `lost_*` classes, phase attribution | either beam leaving its path (05B) |
| validity of every sample | deciding at all | per-sample validity, calibration identity, coverage |
| uncertainty of every estimate | the guard band | the sensor model, propagated through the estimate |

A quantity that is not established in a phase leaves that phase
**unconfirmed**: the monitor may still report a failure on other clear
evidence, but never a success.

### 2.2 Combined multi-axis translation

v2 bounds the **norm** of the centre displacement. Per-axis checks are not
enough: each axis within 5 mm does not make the norm within 5 mm.

- 4 mm along each of three axes is 6.9 mm: `excessive_displacement` under
  v2, yet every per-axis check passes. The 05C criterion
  (`bench-laser-retention/1`) checks each beam on its own and would
  confirm it. The declared geometry pose `combined_4mm_3axes`
  (section 3.1) reproduces exactly this: both bench beams read 4.0 mm.
- Requirement: per sample (or per time bin), each axis gives an
  **interval** for the centre displacement, `[lo_i, hi_i]`, with its
  guard band. Then
  - upper bound `U = sqrt(sum_i max(|lo_i|, |hi_i|)^2)`;
  - lower bound `L = sqrt(sum_i dist(0, [lo_i, hi_i])^2)` (zero for an
    axis whose interval contains zero);
  - **success** needs `U <= 5 mm` in every sample of the interval,
    with every axis bounded;
  - **failure** needs `L > 5 mm` persistently, or a loss;
  - otherwise **unknown**.
- Because the endpoints of v2's phases are not all task events a monitor
  knows precisely, and a transient can return, a monitor bounding every
  sample is conservative for success (it never confirms a trial whose
  endpoints moved too far) and may disagree with v2 on transients that
  return; such disagreements are false failures or unknowns, not false
  successes.

### 2.3 Surface movement versus centre movement

A distance sensor measures **where a surface point is along its beam**,
not the centre.

| Situation | Surface reading versus centre | Consequence |
|---|---|---|
| flat face normal to the beam, translation | equal along the beam; zero across it | exact on that axis, blind to the others |
| curved face, translation across the beam | changes by `r - sqrt(r^2 - d^2)`: second order, sign-ambiguous | cross-talk; not a measurement of the across-beam axis |
| any face, rotation by `theta` about an axis at lever arm `a` from the beam's surface point | moves by about `a sin(theta)` plus `d (1 - cos(theta))` (`d`: depth of the face from the rotation axis) | a rotation reads as a translation (05C's false failures) |
| **two opposite surfaces along one line** (a pair) | half the difference of the two readings is the motion of their **midpoint**; half the sum is the change of the **apparent width** | for an object symmetric about its centre, the midpoint is the centre along that line: curvature cross-talk and pure translation across the line cancel; a width change flags a rotation or a curved surface sliding, and bounds the surface-versus-centre error |

Requirement: an estimate of a centre displacement from surfaces must state
which of these applies. A single surface is a bound on the centre only
with an assumption about rotation; a pair bounds the centre by its
midpoint plus half the width change. Where neither holds, the axis is
**not established**.

### 2.4 How rotation, geometry and placement affect each estimate

| Effect | Bottom beam (10 mm off axis, upward) | Side beam (free axis, grasp height) | Closing-axis pair (section 5) |
|---|---|---|---|
| rotation about the **closing axis** (the pads' pivot, the easy mode) | reads `10 mm * sin(theta)` plus the face's `d (1 - cos(theta))`: 0.97 mm at 5 degrees, 2.2 mm at 10 degrees (geometry check) | small, through the face's depth | none on a symmetric object (the pads keep the faces in their planes) |
| rotation about the **free axis** (resisted by flat pads) | about 0.1 mm at 5 degrees | none | reads the depth below the centre times `sin(theta)`: 1.1 to 1.3 mm at 5 degrees below the Franka fingertips; flagged by the width change |
| rotation about the **vertical** (yaw, resisted by flat pads) | none | a box's corner advances (0.2 to 0.4 mm at 10 degrees); a diagonal box 2.9 mm | width change of a box, midpoint unchanged |
| object geometry | the bottom face must cover the beam (all development objects do, 05B) | the free face at the grasp height | the gripped faces must be reachable by the beam (section 5) |
| placement | the reference is per trial, so placement offsets cancel | as bottom | as bottom |

### 2.5 Validity, uncertainty and abstention

Unchanged from 05B, and required of any new observation:

- every sample carries validity (`valid`, `no_return`, `out_of_range`,
  `dropout`, `uncalibrated`) and a one-sigma uncertainty from the
  declared sensor model;
- a reference needs enough valid samples at rest, a small spread and a
  margin to the measuring range;
- coverage: no gap over 0.1 s between valid samples of an axis in the
  assessment interval;
- calibration identity, unit and quantity must match the declaration;
- **when a required quantity cannot be established** (missing sensor,
  invalid reference, coverage gap, inconsistent readings, ambiguity
  between surface and centre beyond the tolerance, or an axis without an
  observation) **the outcome is `unknown`**, never `success`.

Joint positions are the controller's own sensors and part of the policy's
loop. They may add evidence (a consistency check, a reason to abstain, or
supporting evidence of a failure seen by an independent sensor) but **can
never establish a success on their own** (section 3).

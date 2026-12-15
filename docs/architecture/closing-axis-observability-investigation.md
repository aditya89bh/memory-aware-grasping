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

## 3. Joint-position sensing (C03)

### 3.1 The checks

`benchmarks/closing_axis/feasibility.py` (`closing-axis-feasibility/1`)
holds every check of sections 3 to 5. They were declared before they were
run, on six development objects per gripper (boxes of 30 and 50 mm, a
diagonal box, cylinders of 30/40/70 mm, a sphere; no reserved object):

- **geometry**: the object grasped headless, then moved alone (fingers
  unchanged) through 14 declared poses: ±2, ±5 and 8 mm along the closing
  axis, 5 mm along the free axis and down, two combined three-axis
  translations (3 and 4 mm per axis), tilts of 5 and 10 degrees about the
  closing and free axes, a 10 degree yaw, and a tilt with a closing
  translation. Every candidate probe is read per pose (ideal rays, no
  noise): the change is its sensitivity.
- **functional**: grasp, remove the support's collisions, load the
  object's centre of mass for 1 s with a declared wrench, release for
  0.5 s. Loads: none; closing +20 N, +40 N and -40 N; a 0.25 N m tilt
  about the closing axis with 5 N down (the 05C perturbation families and
  magnitudes, applied the same way).
- **exposure**: how far each of the 15 development objects reaches below
  the fingertips when held (needed by section 5).

Headless approximation, declared: the force actuator (`force_pid`
scene) is driven by a stiff position loop saturated at the frozen adaptive
controller's hold effort (Franka 30 N tendon force, Robotiq 3.5 N m
driver torque); the ROS 2 trajectory backend reaches the same limit with
different transients. Results: `results/closing_axis/feasibility/`
(`geometry.json`, `functional.json`, `exposure.json`). Ground truth (object
pose, pad positions, unobserved joints) is recorded under `offline` for
analysis only; no probe reads it.

The headless Franka reproduces the 05C mechanism: 20 N along the closing
axis is held (0.12 to 0.31 mm), 40 N drives the object 20 to 30 mm or out
of the grasp.

### 3.2 Franka: what the joints show

The Franka hand has two slide joints, one per finger, coupled by a soft
equality constraint and driven together through one tendon (the
actuator acts on their mean). The application observes **both** joints
(`adapters/franka.py`: `finger_joint1`, `finger_joint2`).

| Load (6 objects) | Object closing displacement | Half the joint asymmetry | Aperture change (sum of joints) |
|---|---|---|---|
| none | 0.00 to 0.01 mm | 0.00 mm | 0.00 mm |
| closing 20 N | 0.12 to 0.31 mm | 0.11 mm | 0.00 to 0.14 mm |
| closing 40 N, held | 20.0 to 30.2 mm | 0.18 mm | **+39.6 to +60.1 mm** |
| closing 40 N, lost (2 objects) | object gone | 0.18 mm | +50 mm, or **-62 to -64 mm** after the fingers closed on nothing |
| tilt 0.25 N m | 0.00 to 0.47 mm | 0.00 to 0.04 mm | -2.4 to +1.7 mm |

Findings:

- **Common-direction movement is tiny.** While the object is clamped, both
  fingers move together by at most 0.18 mm (the soft equality's
  compliance). Half the joint asymmetry follows the object to within
  0.2 mm, but the object barely moves.
- **The closing-axis failure mechanism is the fingers being back-driven
  open, not a common-mode shift.** Under 40 N the load on one pad exceeds
  what the hold effort resists; the equality opens the other finger with
  it, so the aperture grows by about twice the object's displacement and
  the object travels with the opening finger. The asymmetry stays below
  0.4 mm throughout.
- 05C's records explain its false successes the same way (mechanism only):
  in every one of the 15 Franka `closing_40n` trials the observed aperture
  went from 24.5 to 69.2 mm before the load to 85.5 to 95.5 mm during it
  (both fingers at their limits), while every `closing_20n` aperture
  stayed within 0.2 mm.
- **What the joints establish:** finger movement, measured. An aperture
  change says the clamp changed. It does not say where the object is:
  with the aperture open the object may lie anywhere between the pads
  (it travelled 20 to 30 mm here; it could stay put), and with the
  aperture shrinking the object may be gone (-63 mm). Object movement is
  *estimated* from the joints only while the clamp is intact, as the
  pads' common mode, and then it is below 0.4 mm here.
- Whether the real hand back-drives like this is not established. The
  simulated coupling is a soft constraint; the real hand's fingers are
  driven by one motor through a mechanical transmission. No hardware
  claim is made.

### 3.3 Robotiq: what the joints show

The 2F-85 is a coupled linkage: one actuated driver joint per side tied
by an equality (right = left), four-bar followers (`connect` equalities)
and **passive follower joints**, so the pads pivot. The application
observes only `left_driver_joint` (as the real gripper reports one
position); the right driver and both followers are simulator state.

| Load (6 objects) | Object closing displacement | Observed driver change | Unobserved: follower pivots |
|---|---|---|---|
| none | 0.00 to 0.04 mm | 0 to 9.6 mrad (sphere settling) | up to 45 mrad (sphere) |
| closing ±20 N | 0.11 to 0.37 mm | -1.5 to +13.7 mrad | antisymmetric, up to 14 / 59 mrad |
| closing ±40 N | 0.19 to 0.55 mm | -4.0 to +18.2 mrad | antisymmetric, up to 22 / 68 mrad |
| tilt 0.25 N m | 0.00 to 0.01 mm held; one loss (30 mm cylinder) | 0.06 to 1.0 mrad; 253 mrad at the loss | symmetric |

Findings:

- In this model the linkage **does not back-drive** under 40 N along the
  closing axis: the object moves at most 0.55 mm. A closing load shows up
  as an antisymmetric pivot of the followers, which the application
  cannot observe.
- The single observed driver joint cannot separate the fingers: both
  drivers move together by construction, so **finger asymmetry and
  common-mode movement are unobservable from the joints**. The driver
  responds to the clamp closing further (253 mrad when the cylinder was
  lost) and to settling, not to where the object is along the closing
  axis.
- Independent object displacement **cannot be inferred** from the
  Robotiq joints.

### 3.4 Conclusion for joint positions

| | Franka | Robotiq |
|---|---|---|
| measured finger movement | both fingers | the driver only |
| estimated object movement | the pads' common mode, only while the clamp is intact | none |
| unobservable | the object's position once the aperture changes | finger asymmetry, common mode, object position |

Joint positions are **supplementary evidence only**: they come from the
controller's own loop and cannot establish a success (05B section 1.4;
05D requirement). Two supplementary uses are defensible:

1. **Abstention**: a clamp change during the assessment interval (Franka
   aperture change, Robotiq driver change beyond the declared settling)
   means the clamp no longer constrains the object; a success then needs
   a direct independent observation of the closing axis, otherwise
   `unknown`.
2. **Consistency**: a large closure (fingers closing onto nothing) that
   the independent sensors do not reflect is inconsistent evidence, so
   `unknown`.

They would have turned 05C's four false successes into abstentions, not
into failures: the joints do not show that the object moved more than
5 mm, only that it was free to.

## 4. Break-beam sensing (C04)

### 4.1 Candidate and placement

A break-beam (through-beam) is an emitter and a receiver: it reports only
**blocked** or **clear**. To see closing-axis motion it must cross the
object's path along the closing axis, so it runs along the free axis
(clear of the bench lasers) at a closing-axis offset just outside a
gripped face. The checks place a pair at `±(w/2 + 5 mm)`, `w` the
object's **declared width**, 3 mm below the lowest finger point, so that
a face moving 5 mm towards a beam blocks it. A light curtain (one beam
per millimetre over ±60 mm, 121 beams) was evaluated alongside it in the
geometry check.

### 4.2 Results

| Question | Finding |
|---|---|
| **finger occlusion** | the gripped faces carry the pads, so a beam at the grasp height would sit inside a finger. Only below the fingertips is the closing-axis path clear. Franka: the fingers slide horizontally and never cross the plane. Robotiq: the fingertips reach below the object for 11 of 15 development objects (section 5.3), so there is no clear plane at all for those |
| **static obstructions** | the support lies under the object, below the plane; nothing blocks either beam at rest (0 of 60 functional cases blocked at the reference) |
| **sensitivity, magnitude** | none: a beam says only whether the face passed its offset. At exactly 5 mm, the Franka beams tripped on 3 of 10 declared poses (one direction for some objects, the other for others): the trip point is the declared width plus the contact geometry, not a measured edge. At 8 mm, 5 of 6 objects tripped on the side moved towards |
| **object geometry** | the sphere **never** trips, even at 8 mm: below the fingertips its cross-section is narrower than its declared width, so the face never reaches `w/2 + 5 mm` at that height. A curved or tapered object needs a placement from its shape at the beam's height, not its width |
| **translation and rotation** | free-axis and vertical translation and all declared rotations left both beams clear; a rotation large enough to swing an edge past the offset would trip it, as a translation would |
| **dynamic loads** | Franka 40 N: the beam on the side the object moved to was blocked for 99 to 101 of 150 samples when held at 20 to 30 mm, 11 to 20 samples while a lost object fell through; never on the other side; never at 20 N or under the tilt. Robotiq: never blocked (no exposure, and 0.55 mm of motion at most) |
| **resolution** | one bit per beam at its offset; a curtain resolves the edges to its pitch (1 mm): its edge midpoint followed every closing translation exactly (2, 5, 8 mm and the combined poses) and was 0 for free-axis and vertical moves of a box; 1 to 2 mm for a 5 degree tilt about the free axis |
| **missing or invalid observations** | "clear" is also what a dead emitter, a misaligned receiver or a missing object gives. A clear beam is evidence of nothing unless its health is monitored separately (a reference blocking or a second, always-blocked check beam) |

### 4.3 Can break-beams establish what section 2 requires?

**No, not as a pair.**

- **Bound too loose to combine.** A clear pair bounds the closing-axis
  displacement only by the offset, 5 mm. With the combined-axis
  requirement (2.2), `U = sqrt(5^2 + f^2 + z^2) > 5 mm` whenever the
  other axes moved at all, so a pair can **never** support a success. Moving
  the beams closer (1 mm) puts them inside the placement and contact
  variation of a nominal width, so they would trip on good grasps.
- **Hidden-state dependence.** Placement depends on the declared width
  and, for curved objects, on the shape at the beam's height. A real
  application would need these from the task declaration (05A's object
  context declares no dimensions today) or from a measurement; the
  aperture at grasp is a joint reading and cannot be the sole basis. A
  beam pair re-positioned per object is a mechanical set-up step per
  task, with its own calibration.
- **A light curtain** avoids the declared width and gives edges at 1 mm
  resolution, but it observes exactly what a closing-axis laser pair at
  the same height observes (section 5), with 60 times the beams, a coarser
  resolution (1 mm against 0.01 mm) and the same accessibility limit. It
  adds nothing the pair does not, except binary robustness.
- **Useful as a fault indicator only.** A beam that stays blocked while
  the lasers claim the object is within tolerance is inconsistent
  evidence; this is not needed once a pair measures the face directly.

Break-beams are **not recommended**.

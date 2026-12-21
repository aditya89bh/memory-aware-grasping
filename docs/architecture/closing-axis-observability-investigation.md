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

## 5. An additional laser, comparison and recommendation (C05)

### 5.1 Candidates

All are world-fixed displacement lasers with the 05B sensor class
(`laser-displacement-model/1`: 50 to 150 mm range, 0.076 mm one-sigma),
read as ideal rays in the checks (`feasibility.probes`):

| Probe | Beam | Reads |
|---|---|---|
| `finger_back_pos/neg` | along the closing axis at the pad height, 120 mm out, inward | the back of a finger: the finger's position, not the object's |
| `object_low_pos/neg` | along the closing axis **3 mm below the lowest finger point**, 120 mm out, inward | a gripped face where it extends below the fingertips |
| `oblique` | horizontal at the grasp height, 45 degrees between the closing and free axes | whatever face it meets first |
| `laser_bottom_mirror` | the bottom beam mirrored across the closing plane (10 mm the other side) | a second point of the bottom face |

### 5.2 Visibility, interference and sensitivity

From the geometry check (object moved alone, fingers fixed) and the
functional check (dynamic loads):

| Probe | Finger interference | Closing-axis sensitivity | Cross-talk | Rotation |
|---|---|---|---|---|
| finger back (one or a pair) | it **is** the finger | 0 in the geometry check (the object moved, the finger did not); in the functional check it follows the object only while the clamp holds | none from the object | Robotiq: the followers pivot, so the reading moves 1 to 2.5 mm with no object motion |
| object low, single | none on the Franka (fingers slide horizontally, lowest point fixed at 136.8 mm) | **exact**: 2.00, 5.00, 8.00 mm on all six Franka objects | curved faces: 0.36 to 0.86 mm per 5 mm free-axis move; sphere: 3.2 mm per 5 mm drop; diagonal box: 2.9 mm under a 10 degree yaw | tilt about the free axis: 1.1 to 1.3 mm per 5 degrees |
| **object low, pair (half-difference)** | as single | **exact** for every declared translation, combined poses included (4.00 mm in `combined_4mm_3axes`) | **cancels**: equal on both sides for curvature, free-axis moves, the sphere's drop and yaw, so the midpoint stays at 0 | tilt about the free axis remains (1.1 to 1.3 mm per 5 degrees, both sides the same way); tilt about the closing axis: none |
| oblique | none | flat faces: **one direction only** (7.07 mm for -5 mm, 0.00 for +5 mm: the face recedes behind the pad); curved: 0.65 to 0.77 mm/mm | equal response to free-axis moves; shape-dependent | small |
| mirrored bottom | as the bottom beam | none | as the bottom beam | **observes tilt about the closing axis**: the two bottom points move oppositely (-0.97 / +0.78 mm at 5 degrees, -2.15 / +1.38 mm at 10 degrees) |

Functional (dynamic) check, estimator error against the simulator
(offline):

- **Franka low pair**: at most 0.01 mm on boxes, 0.19 mm on the 40 mm
  cylinder, 0.31 mm on a 50 mm box rotating under the tilt, while the
  object moved 20 to 30 mm under 40 N. It read the object in every
  sample of every held case. During the two losses (70 mm cylinder,
  diagonal box) it read the falling object with errors up to 3 mm until
  the face left the beam.
- **Finger-back pair**: with the clamp intact (|opening| <= 1 mm) the
  midpoint followed the object to 0.5 mm on the Franka and 1.8 mm on the
  Robotiq (diagonal box under 40 N, pivoting followers). An apparent
  opening of up to -4 mm occurred on held Robotiq objects (sphere,
  diagonal box) from pivoting alone. A one-sided clamp check (opening
  <= 1 mm) **accepted a lost Franka object** whose fingers had closed by
  62 mm: a clamp test must be two-sided, and on the Robotiq a two-sided
  test at the millimetre level rejects good grasps.

### 5.3 Accessible surfaces and applicability

A gripped face is reachable only below the fingertips. With a **fixed**
bench plane 3 mm below the lowest point the fingers ever reach:

- **Franka**: the fingers slide horizontally; their lowest point is
  136.8 mm at every aperture, so the plane is at 133.8 mm. All 15
  development objects reach below it by 9.8 to 24.8 mm when held
  (`exposure.json`): **15 / 15 observable**.
- **Robotiq**: the pads swing down as they close, from 139.8 mm open to
  126.4 mm closed. A plane below their whole range (123.4 mm) lies below
  the bottom of 14 of 15 development objects held at the grasp height;
  the 70 mm tall one reaches 0.4 mm below it, less than a laser spot.
  Even a plane fitted to each grasp (not a
  fixed bench) reaches only 4 of 15 objects (5.7 to 8.7 mm below the
  pads). **Not observable** on this bench.

### 5.4 Calibration

- **Pair**: both lasers on one line along the closing axis (a gauge bar
  of known length between them sets their relative offset); the plane's
  height verified with a gauge block against the fingertips' lowest
  point; the per-trial reference on the support before the grasp (as
  05B). The half-difference needs only the two readings' changes; no
  object dimension is used.
- **Mirrored bottom beam**: both beams' free-axis offsets (`±a`) from a
  gauge; the bottom face's depth below the grasp point
  `d = grasp_height - (beam origin + reference reading)` follows from the
  bench geometry and the reference, not from a declared object height.

### 5.5 The four configurations

| | (1) existing optics + joints | (2) + break-beams | (3) + one additional laser | **(4) minimal hybrid** |
|---|---|---|---|---|
| sensors per gripper | 2 lasers; joints | 2 lasers + a pair of beams placed per object; joints | 3 lasers (object low, one side); joints | **Franka: 2 + closing-axis pair + mirrored bottom; Robotiq: 2 + mirrored bottom; joints supplementary** |
| closing-axis centre (Franka) | not established; clamp change → abstain | bound of 5 mm only: no success ever under the combined bound | surface only: curvature, sphere drop and yaw cross-talk up to 3.2 mm | **measured, to 0.3 mm in the checks, cross-talk cancelled** |
| closing-axis centre (Robotiq) | not established | not reachable | not reachable | **not established**: limitation |
| combined-axis bound | not possible (closing axis open) | not possible | possible with a surface bound | possible |
| tilt about the closing axis (05C false failures) | ambiguous | ambiguous | ambiguous | **observed** by the mirrored bottom beam; the vertical centre estimate is corrected |
| declared object dimensions | none | width (and shape at the beam's height) | none | none |
| 05C false-success mechanism | abstains (if joints are used) | would trip on 20 to 30 mm moves | detects | detects and measures |

### 5.6 Recommendation

**Configuration (4), the minimal hybrid**, as an experimental candidate:

1. Keep the two 05B lasers.
2. **Franka**: add a closing-axis laser pair on a fixed plane 3 mm below
   the fingertips (133.8 mm), 120 mm either side of the grasp axis. Its
   half-difference is the closing-axis motion of the object's midpoint
   below the fingers; its half-sum (apparent width change) flags
   curvature or rotation and widens the bound.
3. **Both grippers**: add the mirrored bottom beam (10 mm the other side
   of the closing plane). The two bottom points give the tilt about the
   closing axis as a **diagnostic** and correct the vertical centre
   estimate for it, which addresses 05C's false-failure mechanism.
4. **Joints**: supplementary only, for abstention on a clamp change and
   for consistency (section 3.4). Never for a success.

Rationale: the pair is the only candidate that measures the closing axis
directly, needs no object dimension, cancels the cross-talk a single
surface suffers, is the same sensor class as 05B (one model, one
calibration procedure) and observed all 15 Franka development objects.
Break-beams cannot support the combined bound; an oblique laser is blind
in one direction on flat faces; finger lasers bound the object only
through a clamp assumption.

**Limitation (Robotiq).** No candidate establishes the Robotiq's
closing-axis object displacement: the gripped faces are under the pads,
the fingertips sweep below the objects, the only observed joint cannot
separate the fingers, and finger lasers are contaminated by the pivoting
followers at the millimetre level. In these checks the simulated Robotiq
linkage did not back-drive (0.55 mm at 40 N, every object), and 05C had
no Robotiq false success, but that is a property of the simulated
mechanism, **not an observation**. Under section 2 a Robotiq success
therefore cannot be confirmed; the candidate monitor (C07) abstains on
it. Whether to accept the Robotiq closing axis as unobserved, investigate
another modality (a camera or tactile pads), or keep Robotiq out of
confirmation-based collection is a decision for the owner (results doc,
decisions).

**Remaining blind spots of the recommendation** (Franka):

- tilt about the **free** axis biases the pair's midpoint by the depth
  below the centre times `sin(theta)` (1.1 to 1.3 mm per 5 degrees) and
  is not seen by the width change or the bottom beams; flat pads resist
  this rotation;
- an object whose part below the fingertips is not symmetric about its
  centre (none in the development set) would bias the midpoint;
- the grasp-phase is covered because the reference is taken on the
  support, but the fingers must not cross the plane during the grasp
  (Franka: they never do).

## 6. Closing-axis observability checks (C08)

**Development-only design checks, not acceptance.** The cases were
declared in `benchmarks/closing_axis/checks.py` (`observability_cases`)
before they were run, and every result is recorded in
`results/closing_axis/checks/observability.jsonl`, with a summary in
`observability_summary.json`. Nothing was tuned to them. They use their
own sensor-noise seeds (54000 onwards), distinct from 05B, from 05C and
from the formal protocol (section 8).

### 6.1 What was run

The suite has 304 headless trials:

- both grippers;
- all 15 development objects (scenario set v2, development split,
  exclusions removed);
- ten loads, each applied for 1 s at the object's centre of mass after
  support removal:
  - none;
  - closing ±10, ±30 and ±50 N, in both directions;
  - combined closing + free + down at 15 N and at 25 N per axis;
  - down 80 N (object loss);
- two empty closures per gripper.

Each trial uses the `force_pid` scene with the 05B bench and the
candidate beams, and `feasibility.Hold` at the frozen hold effort. The
bench samples every beam at 100 Hz through the sensor model. Three
assessments are made of each trial:

- the candidate monitor `closing-axis-retention/0.1` (C07), with the
  application's aperture as supplementary evidence;
- the 05B/05C monitor `bench-laser-retention/1`, which uses the two 05B
  beams;
- **offline only**, criterion v2 computed from the simulator's object
  poses.

### 6.2 Results

Candidate monitor against v2:

| gripper | v2 retained | v2 failure | v2 invalid (reference) | empty closure |
|---|---|---|---|---|
| Franka | 74 success | 76 failure | 0 | 2 unknown |
| Robotiq | 100 unknown | 30 failure | 20 failure | 2 unknown |

`bench-laser-retention/1` on the same trials:

| gripper | v2 retained | v2 failure | v2 invalid | empty closure |
|---|---|---|---|---|
| Franka | 74 success | 72 failure, **3 success**, 1 unknown | 0 | 2 unknown |
| Robotiq | 100 success | 30 failure | 20 failure | 2 unknown |

- **Candidate monitor:**
  - **No false success and no false failure** on either gripper.
  - Every Franka trial in which v2 failed was detected.
  - Every Franka retained trial was confirmed: the largest upper bound
    was 3.7 mm, on `cyl_s040_h060_m0050_f100` under the combined 15 N
    load, with 2.3 mm of true displacement.
- **05C's false-success mechanism is reproduced, and it is closed.**
  - `bench-laser-retention/1` confirmed three Franka trials in which the
    object was pushed 12 to 17 mm along the closing axis:
    `box_s050_h050_m0080_f050` at closing ±50 N, and
    `cyl_s060_h060_m0250_f100` at closing +50 N.
  - On a wide object pushed along the closing axis the two 05B beams see
    nothing, because the bottom and side faces move within their own
    planes.
  - The candidate's low pair measured the displacement directly, and the
    lower bound alone exceeded the tolerance.
  - The other closing-axis failures were detected by both monitors,
    because the object also left a 05B beam's path.
- **Robotiq: abstention by design** (section 5.6). Every retained Robotiq
  trial is `unknown` (`closing_axis_unobserved`). The 05B monitor's 100
  Robotiq confirmations are not supported by any closing-axis
  observation.
- **Empty closure**: both monitors abstain (`reference_insufficient`,
  because nothing is on the support).
- **Reference-invalid trials**:
  - Two Robotiq objects (`cyl_s025_h060_m0050_f100` and
    `cyl_s040_h060_m0250_f050`) were ejected at the grasp, at a peak speed
    of 5.9 m/s, in all ten of their trials. v2 marks these trials
    non-physical (`invalid_evaluation`).
  - The ejection is attributed to the stiff saturated loop of the
    headless `Hold` approximation. These checks do not establish whether
    the frozen controller would eject them.
  - Both monitors report `failure`, because the object did leave the
    bench. Under the protocol, these trials are excluded from the
    confusion counts and reported separately (section 8).
- The Robotiq sphere slipped 21 mm during the grasp in nine of its ten
  trials (`excessive_displacement` before any load). Both monitors
  reported `failure`.

### 6.3 Limits of these checks

- **No trial landed between 2.3 mm and 6.9 mm of displacement.**
  - Under these loads the Franka either holds (at most 0.3 mm at 30 N
    along the closing axis) or is back-driven by more than 12 mm.
  - The tolerance region is therefore exercised only by the monitor's
    unit tests (C07: 4.9 mm gives unknown) and not by physics.
  - A finer load sweep belongs to the formal protocol, not to these
    checks.
- These are headless approximations of the frozen controllers.
  Absolute load thresholds (for example, where back-driving starts) are
  not a ROS 2 result.
- Some lost objects keep accelerating under the constant applied
  wrench, which produces the very large displacements in the records.
  This does not change any classification: the object left the bench
  either way.
- Finger occlusion: on the Franka the plane is 3 mm below the fingers'
  lowest point at every opening (C06 test), so no trial had a finger in
  a pair beam. Occlusion by a foreign body is checked in section 7.

## 7. Rotation and fault checks (C09)

These checks were declared in `checks.py` (`fault_cases`), like section
6, and use their own seeds (55000 onwards). There are 170 trials over
five development objects per gripper (two boxes, a 40 mm cylinder, the
70 mm cylinder and the sphere):

- **rotation**:
  - tilt about the closing axis at 0.1, 0.2 and 0.3 N·m, with a 5 N
    down preload, as in 05C;
  - tilt 0.2 N·m combined with closing 30 N;
  - yaw 0.5 N·m;
  - tilt about the free axis, 0.2 N·m;
- **obstruction**: a 16 × 16 mm plate placed 60 mm along a candidate
  beam, in its own body, from the start of the trial. This was done for
  each candidate beam, with no load and with closing +50 N;
- **offline observation faults**, each with no load and with closing
  +50 N:
  - one pair beam missing;
  - a 0.3 s outage;
  - delivery delayed 0.3 s beyond the decision;
  - a calibration-version mismatch;
  - a pair beam frozen at its reference value (conflicting readings);
  - the mirror beam missing.

The suite was first run with monitor 0.1 (`faults_monitor_0p1.jsonl`).
Both suites were then re-run with 0.2 (`monitor_0p2/`). Every result is
kept.

### 7.1 Results with 0.1

- **No false success.** Every missing, delayed, interrupted or
  miscalibrated beam gave `unknown` when the object was held. It gave
  `failure` or `unknown` when the object was pushed 17 to 27 mm.
- **Frozen pair beam**: `success` when held (correct, because nothing
  moved). It gave `unknown` or `failure` when pushed. A beam stuck at its
  reference turns the closing interval into `[0, d]`, which can never
  give a false success.
- **Obstructed beam**: the same behaviour. The pair and the bottom pair
  stay conservative with one beam blind, because the half-sum and
  `[min, max]` widening absorb it. However, 0.1 **confirmed successes
  from an obstructed beam** (5 of 5 for each of the three Franka beams,
  with no load). These were true successes, but they rest on a foreign
  surface, so they are inconsistent data.
- **Rotation misled the estimate once, with a false failure.**
  - `cylinder_d70` tilted 29 degrees (0.3 N·m), and its centre moved
    4.2 mm.
  - Both bottom points rose (+14.9 mm and +3.7 mm) and the side face
    moved 6 mm, giving a lower bound of 6.5 mm.
  - The bottom pair's `[min, max]` cancels rotation only to first order.
    At large angles, both points move by `h (1/cos θ - 1)` in the same
    direction, and the single side face moves by its height above the
    centre times `sin θ`.
  - `bench-laser-retention/1` also failed this trial, and the 0.2 N·m
    trial at 20 degrees. This is the mechanism of 05C's four Franka tilt
    false failures.
- **Could rotation produce a false success?** Not observed here.
  However, the same terms are of the same size as the tolerance and
  could cancel a real displacement, so it cannot be excluded.

### 7.2 Correction (monitor 0.2) and results

Two changes were made. Both can only turn a verdict into `unknown`, and
both were derived from geometry and the bench declaration, not fitted to
these results:

1. **Rotation widens the single-surface estimates.** The observed tilt
   about the closing axis, plus its 3-sigma band, widens the vertical
   and free intervals by `2 r sin(θ/2)`.
   - This is the largest movement of a surface point relative to the
     centre, for `r <= rotation_lever_m = 50 mm`.
   - 50 mm is the bench envelope; the largest development object is
     `cylinder_d70`, at 46.1 mm.
   - Rotation stays out of the failure decision; it only adds
     uncertainty.
2. **Obstruction check.** The two references of each symmetric pair
   must agree within 6 mm:
   - for the closing pair, the difference is 2 × the 1 mm placement
     error that v2 allows;
   - for the bottom pair, it is 20 mm × tan 2°, or 0.7 mm;
   - the rest is margin.

   Otherwise the reason is `reference_asymmetric`, and the trial cannot
   be a success. Failure evidence is kept, because the bounds stay
   conservative.

Results with 0.2 (the v2 label is offline, as before; the 20 Robotiq
reference-invalid trials are not shown):

| suite | gripper | v2 retained | v2 failure |
|---|---|---|---|
| observability | Franka | 73 success, 1 unknown | 75 failure, 1 unknown |
| observability | Robotiq | 100 unknown | 30 failure |
| faults | Franka | 17 success, 46 unknown | 51 failure, 6 unknown |
| faults | Robotiq | 40 unknown | 10 failure |

**No false success and no false failure in either suite.** Compared
with 0.1:

- **Obstructed beams**: all 15 held trials are now `unknown`
  (`reference_asymmetric`).
- **Rotation**:
  - the 30-degree false failure is now `unknown`;
  - retained trials with an observed tilt of 2.6 degrees or more are
    `unknown` (5 of them; the 40 mm cylinder at 2.1 degrees reaches a
    5.3 mm bound);
  - one v2 failure with a large rotation (`box_s050`, 0.2 N·m, rotated
    about 100 degrees, moved 12.3 mm) is now `unknown`.
- **Combined loads**: one retained trial (2.3 mm of true displacement)
  and the 6.9 mm `cylinder_d30` failure became `unknown`.
- **Margin.** The tilt's own sensor noise (3σ, about 0.9 degrees) adds
  about 0.8 mm to the vertical and free bounds of every trial. The
  largest confirmed upper bound is now 4.86 mm, against a tolerance of
  5 mm. This is a real loss of coverage, and it bears on G4 (section 8).
- **Rotation diagnostic.** The bottom pair's tilt follows the offline
  rotation for flat-bottomed objects (0.4 → 0.8, 7.0 → 7.7, 29.0 → 30.0
  degrees). Its maximum absolute value carries the noise bias above. On
  the sphere it reads noise only; a rotating sphere is harmless, because
  its surface does not move relative to its centre.

### 7.3 What remains unobservable or untested

- **The Robotiq closing axis**: no success can be confirmed (section 5.6).
- **Tilt about the free axis and yaw** are not observed, so they are not
  corrected. They bias the pair's midpoint (Franka: 1.1 to 1.3 mm per 5
  degrees, section 5.6) and the side beam. In these checks, the
  free-axis torque of 0.2 N·m rotated the objects by at most 0.2
  degrees, so this blind spot was **not exercised by physics**.
- **The rotation correction depends on two assumptions**:
  - the bench envelope (every object within 50 mm of its centre);
  - a flat bottom face for the tilt reading. A curved bottom under the
    two beams under-reports tilt, which is a residual risk for tilted
    cylinders lying on their side; none are in the development set.
- **Displacement between 2.3 and 6.9 mm** was not produced by physics in
  either suite (section 6.3).

## 8. Formal validation protocol, declared and not run (C10)

`closing-axis-validation/1` is declared by
`benchmarks/closing_axis/protocol.py` in
`results/closing_axis/protocol/closing-axis-validation-1.json`, with the
trial list in `trials.jsonl`. **No trial has been run.** It needs the
preconditions below and an explicit approval. `protocol.py --check`
recomputes the declaration and fails if the code has changed since.

**Preconditions** (none are met in 05D):

1. The owner has reviewed and approved the sensing design.
2. The owner has decided on the Robotiq closing axis.
3. A ROS 2 bench node exists for the candidate beams, disabled by default,
   built and reviewed under its own task. 05D's sensor is headless only.
4. The monitor is wired as an unauthorised experimental assessment.
5. The design pilot has run.

**Scope**
- Scenario set v2, development split, exclusions removed. The reserved
  split is never read.
- Both grippers, with the frozen controller configuration (unchanged) and
  a seeded initial effort from the 05C grid.
- New seeds (57001 to 57004), distinct from 05B, 05C and the 05D checks.

**Trials**
- 570 natural trials: 15 objects × 19 loads × 2 grippers.
  - free and vertical: none, down 10 / 40 / 80 N, free 10 / 25 N;
  - closing: three magnitudes, low, mid and high, in both directions;
  - combined: 15 N and 25 N on each axis;
  - rotation: tilt 0.1 and 0.3 N·m, free-axis tilt 0.3 N·m, yaw 0.5 N·m;
  - rotation with translation: tilt 0.2 N·m combined with closing mid.
- 6 empty closures.
- 12 occluder runs.
- Eight offline faults derived from the recordings.
- Fault injections are identified by run and never enter G1, G2 or G4.

**Closing-load magnitudes** are chosen per gripper by a design pilot
with the candidate sensing **off**, using criterion v2 only. The rule is
declared in advance:
- low: the largest magnitude at which v2 retains every pilot trial;
- high: the smallest magnitude at which v2 fails every pilot trial;
- mid: between them, aimed at the 2.3 to 6.9 mm band that the C08 checks
  did not reach.

**Gates** (unchanged in substance from 05C):

| gate | requirement |
|---|---|
| G1 | ≥ 60 valid natural failures in total, ≥ 20 per gripper, at most 4 counted per object |
| G2 | no false success, per gripper |
| G3 | no success on any fault, occluder or empty closure |
| G4 | ≥ 90 % of valid successes confirmed, per gripper; unknown counts as not correct; no pooling with earlier runs |
| G5 | no cluster of 3 or more disagreements per object or load family without a recorded physical explanation |
| G6 | no evaluator field in bench or monitor records; reference kept apart |

**Analysis rules**
- **Reference-invalid trials**: excluded from G1, G2 and G4, and listed
  separately.
- **Unknown**: never correct and never a false success. The abstention
  rate is reported.
- **Correlated repetitions**: there is one trial per key. Objects are the
  unit of correlation: G1 caps failures per object, and rates are also
  reported per object.
- **Uncertainty**: exact Clopper–Pearson 95 % intervals per gripper, per
  object and per load family, for false success, confirmed success,
  detected failure and abstention.
- **Rotation**: reported as a diagnostic only.
- **Changes**: any change after the first trial is a new protocol
  version.

**Expected outcome, stated before any run.**
- The Robotiq fails G4 by design, because every Robotiq success is
  `unknown`.
- The Franka G4 margin is narrow: the largest confirmed bound in C09 was
  4.86 mm, and rotation and noise widening reduce confirmations.

**Frozen hashes** (sha256 of canonical JSON or of file bytes):

| item | sha256 |
|---|---|
| protocol | `bf037dd3ec423fd267a7b860c28f378970ec6b923438cc1864dbafd707d99f29` |
| monitor parameters (`closing-axis-retention/0.2`) | `74ad50e0f5b625ac7cea22754c1642cfb002278d755a0d796fd58350723857de` |
| sensor set and calibration | `83371f8db60838e772f26d5aae36c56c9d8d103f754a18bc6344ca8885042930` |
| criterion v2 thresholds | `373642f2d8161988c439626a301c9230fb810fc4468c21139d4e9b9c5bf07d4c` |
| gates | `70bf37dd18f76b90528b7ef19ac5db12a438e7906bd88271a7235feb40770b00` |
| analysis rules | `346f4aae63e27778184e876d3c2672c0970bde094f3cd7dd40fa0fcdd1523979` |

The declaration also lists the sha256 of the monitor, criterion, sensor,
evaluation and controller-configuration sources.

## 9. Regression (C11)

**What 05D changes outside new files.**
- `scenes.scene_xml` and `write_scene` gain an opt-in `closing_sensors`
  flag. It defaults to off and requires `bench_sensors`.
- Two test registrations are added.
- No controller, controller configuration, gripper model, application
  module or 05B/05C sensing module is modified. `git diff 6d51afa` shows
  no change to `config/`, the models or `application/`.

**New regression test** (`test_closing_axis_protocol`) covers:
- the declared protocol matches the code it freezes;
- the protocol and the checks use development objects only, with their
  own seeds;
- four recorded check rows are reproduced exactly by the current monitor
  and bench (seeded, headless);
- the candidate beams are absent unless requested.

`test_closing_axis_sensors` (C06) checks that the 05B beams are
unchanged and that the 05B scene is identical without the flag.

**Local results** (this branch, before C11):
- `scripts/check.sh --ros` passed: ruff, ruff format, mypy, clang-format,
  77 repository pytest tests, colcon build, and colcon test with 50
  `grasping_simulation` tests and 124 `grasping_control` tests, including
  the ROS 2 integration, observation-boundary and evaluator-isolation
  tests.
- After C11: `test_closing_axis_monitor` and `test_closing_axis_protocol`
  pass under colcon.
- CI's repeated launch step (`-R '_ros$' --repeat until-fail:3`): 24 of
  24 tests passed all three repetitions.

**GitHub CI** (the branch's runs; four were queued within 25 minutes and
ran concurrently):

| commit | lint, types, tests | launch tests, repeated |
|---|---|---|
| 0fcb82b (C05) | success | success |
| bc6813b (C07) | failure: `test_hold_ros` (Robotiq cancel during a loaded grasp, 0.7 mm) | success |
| a58c288 (C08) | failure: `test_cancellation_recovery_ros` | success |
| 92baa7b (C09) | success | success |
| c99152e (C10) | success | failure: `test_cancellation_recovery_ros`, `test_command_rejection_ros` |

**Flakiness, reported as observed.**
- Every CI failure is a timing-sensitive ROS 2 launch test of the frozen
  gripper-control path. 05D does not touch that path.
- None reproduced locally in three repetitions.
- The same family failed on the unchanged base commit 6d51afa
  (`test_gateway_ros`, run 49396334700) and passed on its re-run.
- The failures are pre-existing and load-dependent, not caused by 05D.
  They are **not fixed here**, because fixing them would change frozen
  controller behaviour or its tests, which is outside the 05D scope.
- Re-running workflows from this environment is refused (HTTP 403).

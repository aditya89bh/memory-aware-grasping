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

# Outcome sensing investigation

Engineering assignment 05B, work package A. Branch
`engineering/outcome-confirmation-and-experimental-readiness`.

This page investigates how a grasp trial's **physical outcome** could be
established by a sensor that is independent of the grasp policy and of
the evaluator, so that it can act as a `task_level` source of
`outcome-confirmation/1` (05A C05). It is an investigation and a
recommendation, **not** an approved design. Any sensor prototype built
from it is experimental, isolated from production decisions and disabled
by default until approved.

## 1. Sensing requirements (C01)

### 1.1 The test and its phases

Every trial follows the scenario-v2 retention test (stationary gripper,
fingers closing horizontally at the grasp height; see
[experimental methodology](experimental-methodology-hardening-results.md)):

| Phase | What happens | Who knows it happens |
|---|---|---|
| rest | the object stands on the anchored support between the open fingers | the test bench (it placed the object) |
| grasp | the policy closes and settles | the application (its own commands) |
| support removal | the support is moved away; only the fingers hold the object | the test bench |
| load | a load is applied to the object for 1 s (down 2.5, 5 or 10 N, or lateral 2.5 N along x) | the test bench |
| after the load | 0.5 s with no load | the test bench |

The phase boundaries are **task events**: a real test bench or downstream
task removes the support and applies the load itself, so it knows when.
They are not hidden simulator state, and a confirmation source may use
them. Nothing else about the trial (object pose, contacts, the
evaluator's measurements or labels) may be used.

The gripper is fixed to the world in every scene. A sensor fixed to the
world therefore measures motion **relative to the hand** without needing
the gripper's pose.

Closing directions differ: the Franka fingers close along **y** (pads at
±y), the Robotiq pads along **x** (pads at ±x). The object faces that no
finger covers are ±x for Franka and ±y for Robotiq, and the underside for
both once the support is removed.

### 1.2 The outcomes to be established

| Outcome | Definition used here | Minimum information |
|---|---|---|
| **presence** | something occupies the grasp volume between the fingers | one measurement that distinguishes "object surface where the object should be" from "no object" at a known time |
| **retention under a load** | the object is present from the start of support removal to the end of the post-load period, **and** stays within the task's displacement tolerance of where it was held | presence over the whole interval (no gap longer than the fastest loss), plus displacement relative to a reference taken while the object was still supported or just held, in every direction the load can move it |
| **loss** | the object leaves the grasp volume | presence turning to absence, with the time it happened (to attribute it to a phase) |
| **excessive displacement** | the object is still held but moved beyond the tolerance | a displacement measurement whose uncertainty is well below the tolerance, along the directions the object can move |
| **uncertain or invalid** | the measurements cannot support either conclusion | per-sample validity (no return, out of range, occluded, saturated, dropped), coverage of every phase, calibration identity, and an uncertainty that can be compared with the tolerance |

**Presence is not retention, and retention is not acceptable
displacement.**

- The finger positions already show presence (fingers short of the closed
  stop, 04A section D): on development data this agrees with criterion v2
  on 363 of 364 retained/not-retained calls. But a Robotiq 25 mm cylinder
  displaced 56 mm by the load and still held was called present. Presence
  says nothing about where the object is.
- An object can be held throughout and still have moved too far: the
  Robotiq 40 mm sphere is lifted 21 mm by the closing fingers and held
  there (`excessive_displacement`). Retention without a displacement
  bound would confirm it as a success.
- An object can be absent from the grasp volume without falling (pushed
  out sideways and wedged on a finger); "not present" and "fell" are
  different claims.

### 1.3 Quantitative requirements

From the task tolerance, the phase durations and the development data:

| Requirement | Value | Reason |
|---|---|---|
| displacement tolerance (task) | 5 mm | the retention tolerance the project declared before any experiment (03B, `evaluator-retention/1`) for a downstream task. A task requirement, not a value fitted to sensor data |
| measurement uncertainty | ≤ 0.5 mm (1σ ≤ 0.25 mm) along each measured axis | an order of magnitude below the tolerance, so that a guard band of a few σ leaves most of the range decidable |
| range of displacements to measure | about ±60 mm before "absent" | development losses fall > 76 mm; held displacements reach 56 mm |
| sampling | ≥ 50 Hz | a dropped object falls the 50 mm "lost" distance in about 0.1 s (free fall); a gap longer than 0.1 s could miss when a loss started, although its end state is still seen |
| latency | known and bounded (≤ 50 ms) | the source must align samples with task events; latency only shifts samples, it is not part of the decision |
| coverage | every phase sampled, with no gap > 0.1 s | an unobserved phase cannot be confirmed |
| reference | a measurement while the object rests on the support before the grasp | displacement is relative to where the task placed the object |

The tolerance applies to the object's displacement relative to the hand.
Rotation is only constrained indirectly (a tilted object moves its
surfaces).

### 1.4 What a physically plausible independent sensor can and cannot establish

A **physically plausible independent sensor** is a device that could be
bought and mounted on a real test bench, measures a physical quantity of
the object (a surface position, a weight, a light path), has a datasheet
range, resolution, noise and rate, and is neither part of the grasp
policy nor of the evaluator. In simulation it is a model: it may read the
simulated world **only** through a declared measurement model (ray cast,
force sensor) with explicit noise, resolution, rate, latency and range,
and its output is all the application side ever sees.

It **can** establish:

- presence or absence of a surface on its measurement path;
- displacement of that surface along its measurement axis, within its
  resolution and range;
- the time of a change, within its sampling period and latency;
- whether a measurement is valid (return received, within range,
  calibration known).

It **cannot** establish:

- why a failure happened (grasp, load or bench); a task-level failure
  whose cause may lie outside the grasp is `ambiguous` (05A C05);
- motion it does not observe: displacement along an unmeasured axis,
  rotation about its own axis, sliding of a surface that keeps the same
  distance (a flat face moving parallel to itself);
- contact forces, which finger holds the object, or slip that has not yet
  moved a surface;
- anything while it is occluded, out of range or without a return;
- the **evaluator's** quantity: criterion v2 measures the object's
  centre in three dimensions from simulator ground truth. A surface
  sensor measures something different, so disagreement is expected and
  must be reported, not tuned away.

**Independence in simulation.** Every simulated sensor ultimately reads
the same simulated physics as the evaluator; this cannot be avoided.
Independence here means: a separate measurement model with its own
limitations (a ray to the nearest surface, not the object's centre), its
own code path (no import of evaluator modules, no evaluator topic), its
own versioned criterion defined from the task tolerance and the sensor's
uncertainty, and no use of evaluator labels except for offline
assessment.

**Isolation from production.** Sensor observations go to a confirmation
source (a `task_level` monitor), never to a controller, the gateway or the
memory advisor. Its confirmations enter the experience store only under a
confirmation policy that explicitly authorises that source; production
policies authorise none until the source is approved.

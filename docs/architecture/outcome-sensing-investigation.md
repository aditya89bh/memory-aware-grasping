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

## 2. Optical sensing (C02)

### 2.1 Candidates

| Candidate | What it measures | Typical class characteristics (to verify against a chosen datasheet) |
|---|---|---|
| fixed optical **presence** sensor (through-beam or diffuse light barrier) | one bit: is the light path interrupted | switching response about 1 ms; no distance; hysteresis; a dark or transparent object may not switch it |
| **laser displacement** sensor (triangulation, single point) | distance to the first surface on the beam, along the beam | measuring ranges of tens of millimetres around a standoff of 50–150 mm; repeatability of micrometres to tens of micrometres; linearity about ±0.1 % of the range; spot of about 0.1–1 mm; internal sampling in the kHz range; returns lost on dark, transparent or mirror-like surfaces and at steep incidence |
| **camera** tracking (future) | object pose from images | full pose with occlusion handling; needs intrinsic and extrinsic calibration, lighting, segmentation or markers and a pose estimator: a perception pipeline, out of scope here |

### 2.2 Geometry study

`benchmarks/outcome_sensing/optical_geometry.py` (result
`results/outcome_sensing/optical_geometry.json`) places ideal beams
(MuJoCo `rangefinder`: a ray from a world-fixed site to the nearest geom
of another body) in the evaluation scenes of both grippers, for the 15
development objects of scenario set v2 (no reserved object is read). It is
kinematic: objects at rest, displaced by 2 and 5 mm along each axis, or
removed, and the fingers swept over their whole range without an object.
No noise: this is the best the geometry allows.

| Beam (per gripper) | Returns at rest | Axes whose 5 mm shift changes the reading (objects of 15) | Reading with no object | Gripper in the beam |
|---|---|---|---|---|
| **below, offset**: from the floor (z = 20 mm), 10 mm off the support axis along the free axis, upward | 15 / 15 both | z: 15 / 15; x or y: only curved bottoms (sphere 1–2 objects) | Franka: the hand, 164 mm; Robotiq: the base, 183 mm | Franka never; **Robotiq pads at 106.6 mm when closed empty** |
| below, on axis | 15 / 15 (it reads the support until the support is removed) | z only | 92–118 mm (the support) | as above |
| **side, free axis**: horizontal at the grasp height along −x (Franka) or −y (Robotiq) | 15 / 15 both | the free axis: 15 / 15; the closing axis: 10–11 (curved faces, under 1 mm); z: only the sphere | no return (−1) | Franka never; **Robotiq pads at 89 mm when closed empty** |
| side, 20 mm lower | 15 / 15 | as the side beam | no return, or a lower part of the gripper | as the side beam |

Findings:

- **Presence.** Every development object returns on both the offset
  bottom beam and the free-side beam at rest; with the object gone the
  side beam has no return and the bottom beam reads the gripper far above
  the object. Presence is observable.
- **Displacement per axis.** The bottom beam measures vertical
  displacement exactly (a 5 mm drop reads 5.0 mm) for every object; the
  side beam measures displacement along the free axis exactly. Neither
  measures motion along the **closing axis** on flat faces, and neither
  measures rotation. Motion along the closing axis needs the fingers
  themselves to move (or the object to rotate between them), which the
  finger positions already show.
- **Occlusion.** With an object held, the fingers are at the object's
  sides and never between a beam and the measured surface. With the
  Robotiq gripper **closed and empty**, the pads cross both beams at
  nearly the distance a small object's surface had (bottom 106.6 mm
  against 108.0 mm for the 30 mm cylinder; side 89 mm against 85 mm). A
  final reading alone therefore cannot distinguish "held" from "lost
  during the grasp, pads closed" on Robotiq. The loss itself is visible
  while it happens (the surface leaves the beam or moves by tens of
  millimetres for about 0.1 s), so a criterion must use the **whole time
  series**, sampled fast enough to catch that transient, not only the end
  state. This is a limitation to validate, not to assume away.
- **Support.** A beam on the support axis is blocked by the support until
  it is removed; the offset beam is clear of it (support radius 8 mm,
  smallest development object radius 12.5 mm, placement offsets ≤ 2 mm).

### 2.3 Resolution, sampling, noise, placement and calibration

- **Resolution and noise.** The class's repeatability is far below the
  0.25 mm (1σ) requirement; linearity and surface effects (curvature,
  colour, spot size on an edge) dominate. A conservative model is a
  Gaussian noise of 0.05 mm (1σ) and 0.01 mm quantisation, plus an
  explicit dropout probability for lost returns.
- **Sampling.** Internal rates are in the kHz range; what matters is the
  rate delivered to the monitor. 100 Hz gives about ten samples of a
  50 mm fall.
- **Latency.** A few milliseconds in the sensor plus transport; it shifts
  samples relative to task events and must be bounded and recorded, not
  corrected by the criterion.
- **Placement.** Fixed to the bench, not to the gripper or the support:
  one beam upward from below, offset along the axis no finger covers; one
  horizontal along that axis at the grasp height. The Franka and Robotiq
  benches differ (their closing axes differ).
- **Calibration.** The sensor's own range calibration (datasheet), its
  mounting pose on the bench (verified with a gauge block of known
  height and position), and a per-trial zero: the reading while the
  object rests on the support before the grasp. The calibration has a
  version that every observation carries.
- **Occlusion and unavailable measurements.** A reading of no return or
  out of range is an invalid sample, never a distance. A beam blocked by
  the support (on-axis) is unusable until the support is removed.

### 2.4 Simplest useful optical candidate

**Two single-point laser displacement sensors per bench**: the offset
bottom beam (vertical displacement, presence, loss) and the free-side
beam (displacement along the free axis, presence). One beam alone misses
a whole axis of displacement (the bottom beam cannot see the lateral load
on Franka; the side beam cannot see a vertical slip). A presence-only
light barrier cannot establish displacement at all, so it cannot confirm
retention within a tolerance; it would only corroborate loss. A camera is
the future alternative when full pose or rotation is required.

## 3. Load-based sensing (C03)

Analysis from the scenes' masses and the scenario loads; no load sensor
was simulated. Development objects weigh 0.05–0.30 kg (0.49–2.94 N); the
scenario loads are 2.5, 5 and 10 N downward and 2.5 N lateral; the
simulated grippers weigh 0.76 kg (Franka hand, 7.5 N) and 1.05 kg
(Robotiq 2F-85, 10.3 N).

### 3.1 Candidates

| Candidate | What it measures | In simulation |
|---|---|---|
| **gripper mount** force/torque (between the bench and the gripper) | the total wrench the gripper transmits: its own weight, the object's weight and any external load on the object, while the gripper holds it | MJCF `force`/`torque` sensors on a site at the gripper root, exposed by mujoco_ros2_control as a ros2_control sensor (`force_torque_sensor_broadcaster`); 03C proposal 5 |
| **support** load cell (under the support) | the part of the object's weight the support still carries | `force` sensor on the support body |
| **catch fixture** load cell (a tray under the grasp point) | the weight of whatever lies on the tray | a static tray body with a `force` sensor |
| **object weight** (bench scale before and after) | the object's mass, once | a declaration or a single measurement |

Load cells of the needed range (a few to tens of newtons) resolve
milli-newtons; their limitations are drift, temperature, creep, and
vibration of the structure they are mounted on.

### 3.2 What each can establish

- **Mount force/torque.** With the object held and static, every force
  on the object reaches the mount through the fingers, so the mount reads
  gripper weight + object weight + external load. When the object is lost
  the reading drops by the object's weight (and the load stops acting on
  the gripper). It therefore shows **presence of a carried load** and
  **loss**, with a step of 0.5–2.9 N on top of 7.5–10.3 N (5–40 %),
  easily resolved.
- **Support load cell.** Before removal it shows whether the grasp took
  the object's weight off the support (a lift or a weight transfer).
  After removal it reads nothing, whatever happens.
- **Catch fixture.** Shows that something of the object's weight landed
  on the tray, after it landed.
- **Object weight.** Calibrates the expected steps; establishes nothing
  about the trial.

### 3.3 Cases a load measurement cannot distinguish

1. **Held but displaced.** A static object held 20 mm lower, rotated, or
   slid along the pads loads the mount exactly as one held in place: in
   equilibrium the transmitted force does not depend on where the object
   sits between the fingers. The Robotiq 25 mm cylinder held after a 56 mm
   displacement, and the Robotiq 40 mm sphere lifted 21 mm by the fingers,
   both read as perfectly retained. **Load sensing cannot establish
   acceptable displacement.**
2. **Slip during the load.** While the object slides, the friction force
   still transmits the load; the mount sees at most a transient while the
   object accelerates. A slow slip is invisible; a fast one is
   indistinguishable from vibration without a model of the structure.
3. **Lateral load.** The 2.5 N lateral load is transmitted whether the
   object is held in place or has rotated against a pad.
4. **Object resting on the fixture or the floor and on a finger.** A
   partly fallen object shares its weight between the gripper and the
   tray (or floor): the mount and the tray each read a fraction, and the
   split says nothing about where it is.
5. **Loss that the tray does not catch.** An object ejected sideways or
   bouncing off the tray reads as "nothing on the tray", which looks like
   retention.
6. **Contact between the fingers.** On a closed empty gripper the mount
   reads only the gripper; the pad-to-pad squeeze is internal and
   invisible to the mount. This is correct (no object) but must not be
   mistaken for evidence about the grasp.
7. **During the load itself.** The external load is applied to the object
   by the bench, so the mount reads it only while the object is held; a
   loss during the load and a held object differ, but a held object that
   moved too far does not.

### 3.4 Relation to retention

Load sensing answers "is the gripper carrying the object (or something
of its weight)?" That is **presence of a carried load**, the same class
of evidence the finger positions already give (04A): it can confirm a
loss, but never a success within a displacement tolerance. It is also
less independent of the grasp than an optical sensor: the mount is part
of the gripper's own load path. It is useful as corroboration of loss
and as the cheapest add-on on real hardware (many arms estimate the
external wrench at the flange), not as the confirmation of retention.

## 4. Recommendation (C04)

### 4.1 Comparison

| | Optical: two laser displacement beams | Load: mount force/torque (+ catch tray) |
|---|---|---|
| Physical plausibility | high: standard bench sensors, fixed mounts, datasheet characteristics | high: standard load cells; mount F/T is a common add-on |
| Observability: presence | yes (both beams) | yes (carried load) |
| Observability: loss | yes, with the time it happened | yes (mount step; tray after landing) |
| Observability: displacement within 5 mm | **yes** along z and the free axis; not along the closing axis, not rotation | **no** (section 3.3) |
| Implementation complexity (simulation) | low: MuJoCo `rangefinder` sites in the scene, published by the installed `RangefinderLidarPlugin`, plus a sensor-model node for noise, rate, latency and validity | moderate: an MJCF force sensor, a ros2_control sensor interface and a broadcaster, a gravity model of the gripper |
| Hardware transferability | a bench with two brackets per gripper; per-gripper placement because the closing axes differ; surface finish of real objects matters | the mount sensor transfers to any bench or arm; tray placement is bench-specific |
| Failure modes | lost returns (dark, transparent, specular, steep surfaces), occlusion by an empty Robotiq closure near the object's reference distance (section 2.2), unmeasured axis and rotation, misalignment | drift, vibration, weight shared with fixtures, uncaught losses, no displacement information |
| Evidence reliability for confirmation | direct evidence of surface position: can confirm success within the tolerance along the measured axes, and failure | direct evidence of loss only; a success confirmation would be presence, not retention |
| Independence from the evaluator | separate measurement (surface along a ray, not the object centre), separate code path and criterion | separate measurement, but part of the gripper's own load path |

### 4.2 Minimum viable sensing configuration (recommended, experimental)

1. **Two single-point laser displacement sensors per gripper bench**,
   fixed to the bench:
   - **bottom beam**: upward from 20 mm above the floor, 10 mm off the
     support axis along the free axis (Franka x, Robotiq y);
   - **side beam**: horizontal at the grasp height along the free axis,
     100 mm from the grasp point, pointing at it.
2. **Sensor model** (simulation only): the MuJoCo ray to the nearest
   surface, then an explicit model of range limits, quantisation,
   Gaussian noise, dropouts, sampling rate and latency, with a versioned
   calibration. Applications receive only the modelled observation.
3. **A task-level confirmation monitor** that receives the sensor
   observations and the bench's task events (support removed, load
   applied, load released), applies a versioned criterion defined from
   the 5 mm task tolerance and the sensor uncertainty, over the **whole**
   trial, and issues `outcome-confirmation/1` confirmations
   (`task_level`, criterion `object_retention`). Ambiguous or invalid
   evidence gives **unknown**, never a guess.
4. **Load sensing is not part of the minimum configuration.** A mount
   force/torque sensor is the recommended *corroborating* sensor for loss
   if a second, physically different channel is later required.
5. **No camera, no tactile array, no arm, no placement infrastructure.**

### 4.3 Isolation and approval

- The sensors and the monitor are **experimental**: the simulation
  launches them only with an explicit flag (off by default); the default
  launch, the evaluator and every frozen result are unchanged.
- Sensor observations reach only the monitor. No controller, gateway,
  advisor or production node subscribes to them (checked by a boundary
  test, as for the evaluator namespace).
- The monitor's confirmations enter an experience store only under a
  confirmation policy that names its source explicitly. No production
  policy names it; memory decisions therefore cannot use it until the
  project owner approves the source.
- Criterion v2 and the evaluator are not changed. Evaluator results are
  used only offline, to assess the sensor and its criterion.

### 4.4 Known limitations of the recommendation

- Displacement along the closing axis and rotation are not measured.
- The closed empty Robotiq gripper can stand in the beams near a small
  object's reference distance; detecting such losses depends on the
  transient (to be validated in C08).
- Real surfaces (dark, transparent, glossy, deformable objects) are not
  modelled beyond a dropout probability.
- Every number of the sensor model is an assumption for this sensor
  class, not a datasheet of a selected product.

## 5. Experimental prototype (C06)

The recommended configuration is implemented as an experimental,
disabled-by-default prototype. It is started only with
`experimental_sensing:=true` (both `simulation.launch.py` and
`gripper_control.launch.py`, with an object); every other launch is
unchanged, and the composed scene text without the option is
byte-identical to before (`test_retention_sensors`).

| Stage | Component | Output |
|---|---|---|
| Ray | world-fixed `rangefinder` sites in the scene (`grasping_simulation.retention_sensors.BEAMS`), published by mujoco_ros2_control's `RangefinderLidarPlugin` (`config/bench_sensor_plugins.yaml`) | ideal distance on `/sensor_model/raw/<beam>`, read only by the sensor model |
| Sensor model | `bench_laser_sensor_model` node (`retention_sensor_node`, `LaserModel`) | `grasping_interfaces/msg/SensorObservation` on `/experimental_sensing/<beam>` |
| Interface | `grasping_control.experimental.outcome.observation` (C05) | validated observation records |

Sensor model `laser-displacement-model/1`, calibration
`bench-laser-calibration/1`. Every value is a declared assumption for this
sensor class, not a datasheet:

| Property | Assumption |
|---|---|
| Measuring range | 50-150 mm; outside it `out_of_range`, no surface `no_return` |
| Noise | 0.05 mm, Gaussian, independent per sample |
| Resolution | 0.01 mm output quantisation |
| Linearity | +/-0.1 mm smooth systematic error over the span |
| Dropouts | 0.5 % of samples, independent |
| Sampling | 100 Hz delivered (simulation time) |
| Latency | 5 ms from measurement to publication; samples keep their measurement time |
| Occlusion | physical: the ray reports whatever surface it meets first (fingers, support, gripper behind a lost object); not filtered or corrected |
| Reported uncertainty | 0.076 mm (1 sd: noise, quantisation and linearity combined) |

Noise is generated per run and per sensor from a recorded seed
(`sensing_seed`), so a run's observations are reproducible.

Checks at rest, cylinder_d30, both grippers (unit test, compiled scene):
the side beam reads 85 mm (100 mm standoff minus the 15 mm radius) and the
bottom beam the object base minus 20 mm (Franka 97 mm, Robotiq 108 mm).
A live launch (Franka, anchored support) published valid observations on
both beams at about 90 Hz of wall-clock time (the simulation ran slightly
slower than real time). The raw ray topic had exactly one subscriber, the
sensor model.

No evaluator label, criterion v2 field or simulator state other than the
ray is used. The prototype is not an approved confirmation source.

## 6. Independent retention criterion (C07)

`grasping_control.experimental.outcome.criterion`, version
`bench-laser-retention/1`, outputs `success`, `failure` or `unknown` from
the bench observations and the bench's task events only. Its parameters
are declared, not fitted:

| Parameter | Value | Source |
|---|---|---|
| tolerance | 5 mm | task tolerance declared in 03B |
| guard band | 3 standard uncertainties | decision confidence; with the model's 0.076 mm the band is about 0.3 mm |
| persistence | 2 consecutive samples | rejects an isolated sample as proof of failure; a real loss spans many samples at 100 Hz |
| maximum gap | 0.1 s | C01 coverage requirement |
| reference | ≥ 5 valid samples at rest before the grasp, sd ≤ 3 u, range margin ≥ tolerance + guard | C01 reference requirement |

Rules, per beam, over support removal to the end of the post-load period:
a beam is *exceeded* if two consecutive samples clearly exceed the
tolerance or show the surface leaving the measuring path; it is *within*
if every valid sample is clearly within it and coverage holds; otherwise
it is *undecided* (coverage gap, guard band, isolated exceedance). The
trial is a `failure` if any beam is exceeded, a `success` if every beam is
within, otherwise `unknown`. Missing or unexpected sensors, calibration or
unit mismatches, and inconsistent task events give `unknown`. Invalid
samples (dropouts, uncalibrated) only reduce coverage.

The criterion does not reproduce criterion v2: it measures surface
distances along two beams, not the object's centre in three dimensions,
and it cannot see displacement along the closing axis or rotation that
moves no measured surface. Its agreement with v2 is measured offline in
C08; the evaluator and criterion v2 are unchanged.

## 7. Bounded development-only validation (C08)

`benchmarks/outcome_sensing/validate.py` runs development trials through
the full ROS 2 and MuJoCo loop with the bench lasers on
(`experimental_sensing:=true`), the frozen adaptive controller 1.0.0 and
a seeded initial effort from the C10 grid per trial. The criterion
receives only the bench observations and the bench's task events (rest,
support removal, load window, trial end), recorded by the harness from
the application's own phase timeline. Criterion v2 runs **offline**, after
the trial, into separate files (`evaluation_v2.jsonl`,
`evaluator_offline.jsonl`); nothing it produces reaches the criterion, the
controller or a store. `analyse_validation.py` compares the two offline.

**Separation.** The development objects of scenario set v2 were split per
gripper with seed 5081 into `criterion_development` (threshold
development) and `criterion_validation` (held out from development). The
criterion parameters (section 6) were declared before either subset ran,
and the development run changed none of them. The reserved split was not
run. Data: `results/outcome_sensing/validation/` (observations,
verdicts, application records, offline v2, launch log, run and analysis
summaries per subset; the large files gzipped).

**Cases.** Every development scenario of the subset's objects (four loads,
repetition 0), one empty closure per gripper (the fingers closed 0.25 m
from the object), and invalid-observation cases made offline from the
recorded observations: one beam removed, a 0.2 s outage at the start of
the load, and the stream cut at the end of the load.

### 7.1 Results

Grasp trials, bench verdict against criterion v2 (*positive* = success):

| Subset | Trials | TP | TN | FP | FN | Unknown | v2 invalid, bench failure |
|---|---|---|---|---|---|---|---|
| criterion_development | 58 | 52 | 0 | 0 | 0 | 2 | 2 |
| criterion_validation | 66 | 55 | 7 | 0 | 0 | 0 | 2 |

Per class in the validation subset: retained 55/55 success; excessive
displacement 6/6 failure (one Franka load displacement of 18 mm, one
Robotiq grasp displacement of 6.0 mm, four Robotiq sphere grasp
displacements of 21 mm); lost during grasp 1/1 failure. Invalid placements
(1 per gripper and subset) were unknown, as required. No disagreement
with a valid v2 label occurred in either subset: no false success, no
false failure.

**Disagreements and their physical causes.**

- *Development, 2 unknown on retained trials.* Both were the first Robotiq
  trial after a launch: the harness's sensor subscriber was not yet
  receiving, so the reference window had no samples
  (`reference_insufficient`). The criterion did what it should; the
  harness now waits for every beam before the first trial
  (`BenchMonitor.wait_ready`) and the validation subset had none.
- *Both subsets, 4 trials v2 labels `invalid_evaluation`, bench failure.*
  v2 refuses to label these because the simulation was non-physical
  (grasp peak speed 4.7 to 8.2 m/s, joint excursion 0.45 rad). The object
  did move out of the beams, so the bench reports what it measured. They
  are excluded from the confusion counts; they show that a failure
  verdict cannot tell a simulator artefact from a real loss.
- *Empty closures (2 per subset): unknown.* Without an object in the beams
  there is no reference; the criterion does not claim success. An empty
  closure is therefore never confirmed in either direction by this
  mechanism.

**Invalid observations.** In all three removals of both subsets no
verdict became success: successes became unknown, failures stayed
failures (one became unknown when the beam that saw it was removed).

**Latency.** Per trial, the largest delivery delay of an observation:
median 22 ms (development) and 21 ms (validation), maximum 60 and 104 ms.
A failure verdict is available from 0 to 0.11 s after support removal
(median 0) and coincides with v2's failure onset to within 20 ms. A
success verdict is only available at the end of the trial plus the
delivery delay.

### 7.2 Limits of this validation

- It is development-only and small: 124 grasp trials, 9 valid v2 failures,
  of which 4 are one object (a Robotiq sphere) under four loads and 7 are
  Robotiq. No `lost_during_load` case and no Franka grasp loss occurred.
  The failure path is therefore only lightly exercised, and the false
  success rate is bounded only weakly (0 of 9 failures).
  **Corrected in 05C (section 9):** 124 trials, of which 120 grasp trials
  and 4 empty closures; 7 reference-valid failures (6 Robotiq, 4 of them
  the sphere), so 0 false successes in 7. The 9 were bench failure
  verdicts, 2 of them on invalid evaluations.
- Agreement with v2 is consistency with a simulator-side reference, not
  physical accuracy: the bench lasers are a simulated sensor model.
- Retention between 5 mm along an unmeasured axis (the closing axis) or a
  rotation that moves no measured surface is not covered by the cases.
- The mechanism stays experimental and is **not** authorised as a
  confirmation source (section 4.3).

## 8. Operator-confirmation pilot (C09): awaiting annotation

`benchmarks/outcome_sensing/operator_pilot.py` prepares an independent
human confirmation pilot. **No human annotation has been made**, and none
has been simulated: no annotator was available in this work, so the pilot
is delivered as materials and its status is **awaiting annotation**.

**Recording.** 16 development trials (8 per gripper, 2 per load and
gripper, from the C08 development objects; seed 5091), each in its own
launch with the bench lasers and an experimental operator camera
(`operator_view:=true`: one added scene camera, 480 by 360 pixels, beside
the hand; `config/operator_view_plugins.yaml` streams only it on
`/operator_view/color`; it changes no body, joint, actuator or sensor of
the scene, as a test checks). The trials ran the frozen adaptive
controller 1.0.0 with a grid effort, as in C08. Frames are stamped with
the simulation time; the camera delivers 6 to 13 frames per second of
simulated time, enough to see a drop or a slide of the object, not to time
it to better than about 0.1 s.

**Package** (`results/outcome_sensing/operator_pilot/package/`), all an
annotator receives:

- `P01.mp4` ... `P16.mp4`: one video per trial with a caption band (pilot
  id, elapsed time, bench phase), and a four-frame contact sheet each
  (rest, grasped, end of load, end of trial);
- `manifest.json`: pilot ids in shuffled order with the gripper, the load
  and the file checksums; provenance (commit, harness, seed, "rendered
  from the simulation") and the criterion;
- `INSTRUCTIONS.md` (`operator_instructions.md`): the criterion
  (`operator_visual_retention`: success if the object stays in the hand
  without visible movement beyond about 5 mm from support removal to the
  end; failure if it drops, is pushed out or moves further; unknown when
  unsure, never counted as a success) and how to fill in the form;
- `annotations_template.csv`: `pilot_id`, `annotator_id`, `outcome`
  (success, failure, unknown), `observed_failure_phase`, `confidence`,
  `annotated_at_utc` (the annotator's own timestamp) and `note`.

The package holds no trial id, scenario name, bench verdict or evaluator
label. The map from pilot id to trial, the application records, the
offline criterion v2 labels and the bench verdicts are in `sealed/`, which
the annotator must not be given.

**Ingestion** (`operator_pilot.py ingest <output> annotations.csv`)
validates every row (the empty template is refused), turns each row into
an `outcome-confirmation/1` operator confirmation (source
`operator:<annotator_id>`, criterion `operator_visual_retention`, observed
at the annotator's timestamp, received at ingestion) in
`confirmations.jsonl`, and only then opens the sealed files to compute the
agreement with the bench verdict and criterion v2 (`agreement.json`). The
confirmations are **not** submitted to any experience database; the
operator source is not authorised (section 4.3).

**Composition, known from the sealed labels and stated here so the pilot
is read correctly:** criterion v2 labels 13 trials retained, 1 excessive
displacement and 2 invalid evaluation (both Franka, non-physical
simulation). With one valid failure the pilot can measure agreement on
successes and the operator's unknown rate, not the operator's ability to
see failures; a pilot that must test that needs more failure trials.

**Provenance note.** The recorded manifest names commit `d296317`; the
recording ran from a working tree that also held the uncommitted pilot
harness and operator camera, committed together with the recordings in
the pilot's commit. The harness now also records whether the tree was
modified.

### 8.1 Extension (05C C07 and C08): 32 trials, awaiting annotation

The 16 trials above hold one valid failure, too few to test whether an
operator sees failures. 05C adds 16 trials, **P17 to P32**, to the same
package (`operator_pilot.py extend`, seed 5092):

- 8 per gripper, on 8 different development objects per gripper. Objects
  not yet in the pilot come first; none is repeated within a gripper.
- Each trial was designed to show one of four categories, two trials per
  category and gripper:
  - *retention*: the scenario's reference load;
  - *drop*: the largest declared downward pull;
  - *displacement*: the largest declared pushes along the free axis and
    along the closing axis;
  - *ambiguous*: the smallest declared tilt and yaw, near the magnitude
    at which the design pilot began to fail.
- The loads are the perturbations the targeted validation declared from
  its lasers-off design pilot (section 10.2). No extension trial was chosen
  or kept because of its own result.
- Initial effort: drawn from the collection grid. Each trial ran in its
  own launch, with the bench lasers and the operator camera as above.
- Pilot ids P17 to P32 are shuffled, so the order reveals nothing.

**Blindness.** The designed category, the trial id, the object, the effort
and every evaluator or bench result are in `sealed/pilot_map.json` and
the sealed records only. The package gives, per trial, the gripper, a
neutral description of the load ("push 40 N toward one finger") and the
file checksums. `INSTRUCTIONS.md` now also describes pushes toward a
finger and twisting loads. `operator_pilot.py audit` checks that the
package is blind:
- only the expected files are present, and their checksums match;
- the manifest has only whitelisted fields;
- no trial id, object name, effort, designed category or evaluator label
  appears in any file;
- the template is blank and lists every trial once;
- the status is *awaiting annotation*.

The 32-trial package passes the audit. Unlike the first 16, the
extension's composition by evaluator label is not stated here: it stays
sealed until annotations are submitted, and is reported with the
agreement (`agreement.json`) after ingestion.

**Status: awaiting annotation.** No annotator was available in 05C. No
annotation was made or simulated, and no operator confirmation exists.
Annotating the package is for the project owner to arrange. An
annotator receives `package/` only, and `annotations.csv` must list all
32 trials.

**Provenance.**
- The extension ran from `d18b044` with the committed harness, unchanged
  since `e9aa2c8`.
- The manifest records `tree_modified: true` because `extend` checks the
  tree after recording, when its own appends to the tracked `sealed/`
  records already differ from the commit. No source file was modified.
- Three extension trials ended with the release refused after the object
  was lost. As every pilot trial has its own launch, this affected no
  other trial.

## 9. Reconciliation of the C08 counts (05C)

The 05B documents gave the C08 validation as "124 grasp trials" with
"9 valid failures", while the result tables (section 7.1) show TN 0 and 7
for the two subsets. `benchmarks/outcome_sensing/reconcile_validation.py`
recounts every trial once from the raw files (`sensing.jsonl`, the bench
verdicts; `evaluation_v2.jsonl`, the offline reference) and writes
`results/outcome_sensing/validation/reconciliation.json`. No recorded file
changes.

| | development | validation | total |
|---|---|---|---|
| trials | 58 | 66 | 124 |
| grasp trials | 56 | 64 | 120 |
| empty closures | 2 | 2 | 4 |
| reference-valid successes | 54 | 55 | 109 |
| reference-valid failures | 0 | 7 | 7 |
| invalid evaluations (grasp trials) | 2 | 2 | 4 |
| bench unknown | 4 | 2 | 6 |
| TP / TN | 52 / 0 | 55 / 7 | 107 / 7 |
| false successes / false failures | 0 / 0 | 0 / 0 | 0 / 0 |

Per gripper: Franka 57 valid successes and 1 valid failure; Robotiq 52 and
6. The bench unknowns are the 4 empty closures and 2 valid successes in
the development subset (the harness artefact of section 7.1).

**The discrepancy, resolved.**

1. *"9 valid failures"* is the number of bench **failure verdicts** on
   grasp trials of the validation subset, as the C08 analysis counted them
   in its failure latency (`n: 9`) and invalid-observation tallies
   (`failure->failure: 9`). Two of the nine are trials criterion v2 labels
   `invalid_evaluation` (non-physical simulation), which have no reference.
   Reference-valid failures: **7** (one Franka `excessive_displacement`;
   Robotiq: 4 `excessive_displacement` of `sph_s040_h040_m0100_f080`, one
   `excessive_displacement` and one `lost_during_grasp` of
   `cyl_s025_h060_m0050_f100`). The false-success bound of C08 is therefore
   0 of 7, not 0 of 9.
2. *"124 grasp trials"* counts the 4 empty closures; grasp trials: 120.
3. *Invalid placements and empty closures* (section 7.1) are the same 4
   trials: criterion v2 labels an empty closure `invalid_placement`.

The tables of section 7.1 were right; the summary sentences were not. The
05B results document and the protocol now point here.


## 10. Targeted failure validation protocol (05C)

Declared before any validation trial ran. Version
`bench-laser-failure-validation/1`; harness
`benchmarks/outcome_sensing/targeted_validation.py`, analysis
`benchmarks/outcome_sensing/analyse_targeted.py`. **Development only:**
the development objects of scenario set v2 (15 per gripper, the two
excluded capsules removed); no validation-split or reserved object is run.
These trials enter no experience history.

### 10.1 What is unchanged

- Criterion `bench-laser-retention/1` and its parameters (digest
  `b1659e58…`), sensor model `laser-displacement-model/1`, calibration
  `bench-laser-calibration/1`. Nothing about them changes in 05C, whatever
  the results.
- Separation as in C08 (section 7): the criterion sees only the bench's
  observations and task events; criterion v2 and the evaluator's
  trajectory summary are written after the verdict, into `offline/`, and
  compared only by the analysis.
- The policy: the frozen adaptive controller 1.0.0, with a seeded initial
  effort of the collection grid (seed 6002), as in C08.

### 10.2 Perturbations (natural failures)

Failures are produced by external loads on the held object, applied by
the evaluator's wrench plugin like every scenario load. They are
physically plausible disturbances, not sensor faults:

| family | load (world frame) | failure mode it targets |
|---|---|---|
| `down` | force straight down | loss during external loading; excessive vertical displacement |
| `free` | force along the free axis (the beams' axis) | excessive horizontal displacement, observed axis |
| `closing` | force along the closing axis | motion along the axis no beam measures |
| `tilt` | torque about the closing axis, with the 5 N reference load | rotation about the pads' pivot |
| `yaw` | torque about the vertical, with the 5 N reference load | rotation in the horizontal plane |

`tilt` and `yaw` add the scenario set's reference load (5 N down), so the
object is twisted while loaded (criterion v2 records a load magnitude).
The torque support is new and only used here: `SegmentedLoad` and
`Load` default to zero torque, so every scenario load is unchanged.

**Magnitudes (design pilot).** `design-pilot` ran 15 candidates (`down`
20/40/80 N, `free` and `closing` 10/20/40 N, `tilt` and `yaw`
0.25/0.5/1 N*m) on 3 development objects per gripper (seed 6001) **with
the bench lasers off**: there was no sensor observation and no bench
verdict, only criterion v2's label. Rule, fixed before the pilot ran
(`choose_perturbations`): per gripper and family, the *failing* magnitude
is the smallest candidate with a reference-valid failure on at least 2 of
the 3 objects (the largest candidate otherwise); the *boundary* magnitude
is the candidate just below it. Both run on every development object.
Data: `results/outcome_sensing/targeted_validation/design_pilot/`
(`pilot.jsonl`, `pilot_summary.json`, `launch.log.gz`). Provenance: the
pilot ran from a working tree at `a896d52` (the recorded commit) holding
the uncommitted harness and torque support of this commit; the first
attempt stopped at its first torque candidate (criterion v2 needs a
positive load magnitude), which is why `tilt` and `yaw` carry the 5 N
reference load, and the pilot was rerun from the start.

Pilot results (criterion v2 label per pilot object: R retained, D excessive displacement, L lost during load, I invalid evaluation) and the chosen magnitudes (**failing**, *boundary*):

| family | Franka (cyl_s040, cylinder_d70, diag_s030) | Robotiq (box_s030, diag_s030, sph_s040) |
|---|---|---|
| `down` | **20 N: D/R/L**; 40 N: I/L/L; 80 N: L/L/L | 20 N: R/R/D; *40 N: R/R/D*; **80 N: L/L/L** |
| `free` | 10 N: R/R/R; *20 N: R/R/R*; **40 N: L/L/L** | 10 N: R/R/D; *20 N: R/R/D*; **40 N: D/R/D** |
| `closing` | 10 N: R/R/R; *20 N: R/R/R*; **40 N: D/D/D** | 10 N: R/R/D; *20 N: R/R/D*; **40 N: R/R/D** |
| `tilt` | *0.25 N*m: R/R/R*; **0.5 N*m: L/D/R**; 1 N*m: L/L/L | 0.25 N*m: R/R/D; *0.5 N*m: R/R/D*; **1 N*m: R/R/L** |
| `yaw` | 0.25 N*m: R/R/R; *0.5 N*m: R/R/R*; **1 N*m: L/R/L** | 0.25 N*m: R/R/D; *0.5 N*m: R/R/D*; **1 N*m: R/D/L** |

Chosen: Franka `down_20n`, `free_20n`, `free_40n`, `closing_20n`, `closing_40n`, `tilt_0p25nm`, `tilt_0p5nm`, `yaw_0p5nm`, `yaw_1nm` (9; `down` fails at the smallest candidate, so it has no boundary magnitude); Robotiq `down_40n`, `down_80n`, `free_20n`, `free_40n`, `closing_20n`, `closing_40n`, `tilt_0p5nm`, `tilt_1nm`, `yaw_0p5nm`, `yaw_1nm` (10; `closing` and `tilt` reached no failure on two objects, so their largest candidates were taken). With 15 objects per gripper: 285 natural grasp trials. The Robotiq holds much harder than the Franka at the same loads; only the sphere failed under most candidates.

### 10.3 Other cases

- **Empty closures** (natural): 3 per gripper (objects drawn with seed
  6002), the object placed outside the grasp volume as in C08. Criterion v2
  labels these `invalid_placement`; the bench must not confirm success.
- **Occluder runs** (fault injection, physical): an opaque plate across
  one beam, 60 mm from its sensor, present from the start of the launch
  (`sensing_occluder:=<beam>`; no contact, see `retention_sensors`). Per
  gripper and beam, 3 objects (seed 6002), each with the reference load
  (expected retained) and the `down` failing perturbation (expected lost).
  24 trials. These are identified as fault injection and never pooled with
  the natural trials.
- **Offline faults** (fault injection, derived from every natural grasp
  recording; the recorded files are not changed):

| fault | change to the recorded observations |
|---|---|
| `bottom_beam_removed`, `side_beam_removed` | every observation of that beam dropped |
| `outage_at_load_start` | both beams silent for 0.2 s from the load start |
| `side_outage_at_support_removal` | side beam silent for 0.5 s from support removal |
| `cut_at_load_end`, `cut_at_support_removal` | the stream ends there |
| `delayed_delivery` | from the load start, every observation arrives 0.5 s later than recorded; the monitor decides 0.2 s after the trial end, so late ones are missing |
| `wrong_calibration_side` | the side beam reports calibration `bench-laser-calibration/0` |
| `uncalibrated_after_support_removal` | both beams report `uncalibrated` (no value) from support removal |
| `bottom_occluded_during_load`, `side_occluded_during_load` | from the load start, that beam reads the plate (59 mm) |

### 10.4 Beam-path check

`grasping_control.experimental.outcome.beam_path`, `bench-beam-path/1`. A
beam occluded from before its reference measures the occluder and stays
"within" whatever the object does; the criterion cannot see this. The
check compares each beam's reference with the distance the calibrated
bench geometry predicts for the **declared** object (task inputs: shape,
depth along the free axis, height, width) and fails beyond 3 mm. It uses
no simulator state and no evaluator data. Before the validation it was
checked on the C08 recordings only: all 118 grasp trials with a reference
pass, with residuals of at most 0.16 mm; the 2 without a reference fail.
It is evaluated on every validation trial, and the authorisation policy
(if any) requires it.

### 10.5 Counting and acceptance gates

Reference: criterion v2. A *valid failure* is a natural grasp trial v2
labels `lost_during_grasp`, `lost_during_support_removal`,
`lost_during_load` or `excessive_displacement`; a *valid success* one it
labels `retained`. `invalid_evaluation` and `invalid_placement` have no
reference: reported separately, never counted as correct or wrong.

So that repeated failures of one object cannot dominate, the gate counts
at most **4 valid failures per gripper and object** (15 objects: at most 60
per gripper); every failure is still reported.

The provisional gates of the 05C brief, made operational:

| gate | rule |
|---|---|
| G1 failures | at least 60 counted valid failures, at least 20 per gripper |
| G2 false success | zero natural valid failures confirmed as success |
| G3 invalid and missing data | no offline fault of the abstaining kind (all but the two occlusions) turns a verdict into success or gives a false success; every occluder run fails the beam-path check; no empty closure is a success; invalid evaluations are reported, not trusted |
| G4 successes | at least 90 % of valid successes confirmed as success, pooled over this validation's natural trials and C08 (both also reported alone) |
| G5 systematic misclassification | every disagreement explained physically; none that would confirm success wrongly inside the proposed scope; a cluster (3 or more of one gripper and failure mode) in the unsafe direction fails the gate |
| G6 leakage | the monitor subscribes only bench topics and the criterion is called with the bench observations and task events alone (code and tests); the bench records hold no evaluator field; the reference files are separate (`offline/`) |

Rates come with exact (Clopper-Pearson) 95 % intervals. The analysis
(`analyse_targeted.py`, with the offline faults and the beam-path check)
and the gates (`authorisation_assessment.py`) are committed with this
protocol, before the validation runs.

**Smoke run.** Before this commit, the harness ran once on one Franka
object (`cyl_s025_h060_m0050_f100`: its 9 perturbations, an empty closure
and the 4 occluder runs) into a scratch directory, to check that it and
the analysis run end to end. Its trials are discarded; nothing in the
protocol changed after it.

The gates are experimental acceptance gates for this simulation
experiment, not a safety certification and not evidence of real-world
sensor accuracy. If a gate fails, the sensor is not authorised, and
nothing is tuned against this data to pass it.

## 11. Targeted failure validation results (05C C05)

Run from `826c9c0` exactly as declared in section 10 (no change after the
run started): 315 trials in 95 launches, both grippers, exit status 0;
66 trials ended with the release refused after the object was lost and
were followed by a relaunch, as declared. Raw records:
`results/outcome_sensing/targeted_validation/` (bench monitor records
`sensing.jsonl` and `observations.jsonl.gz`; evaluator records apart in
`offline/`). Analysis: `analyse_targeted.py` writes `analysis.json`. All
figures below are from that file; the analysis is offline and the
evaluator was read only after the bench verdicts were recorded.

### 11.1 Natural trials: confusion matrix

285 perturbed grasps and 6 empty closures (291 natural trials). Reference:
criterion v2. Rows: reference; columns: bench verdict.

| | bench success | bench failure | bench unknown |
|---|---|---|---|
| reference success (`retained`) | 136 | 4 | 0 |
| reference failure | **4** | 135 | 0 |

Without a reference, reported separately and never counted as correct or
wrong:

- 6 `invalid_evaluation` (v2 marks the simulation non-physical during the
  grasp: joint excursion above 0.1 rad or peak object speed above
  2.5 m/s; 4 Franka, 2 Robotiq): the bench said failure on all 6.
- 6 empty closures (`invalid_placement`): the bench said **unknown** on all
  6 (`reference_insufficient` on both beams: nothing to measure).

| rate (exact 95 % interval) | all | Franka | Robotiq |
|---|---|---|---|
| false success (failures confirmed as success) | 4/139 = 2.9 % (0.8 to 7.2 %) | 4/84 = 4.8 % (1.3 to 11.7 %) | 0/55 (0 to 6.5 %) |
| false failure (successes reported as failure) | 4/140 = 2.9 % (0.8 to 7.2 %) | 4/47 = 8.5 % (2.4 to 20.4 %) | 0/93 (0 to 3.9 %) |
| failures detected | 135/139 = 97.1 % (92.8 to 99.2 %) | 80/84 = 95.2 % | 55/55 = 100 % |
| successes confirmed | 136/140 = 97.1 % (92.8 to 99.2 %) | 43/47 = 91.5 % | 93/93 = 100 % |
| unknown (valid references) | 0/279 (0 to 1.3 %) | 0/131 | 0/148 |

By failure mode (natural, valid references; reference failures confirmed
as success, and reference successes reported as failure):

| mode | Franka failures (as success) | Franka successes (as failure) | Robotiq failures (as success) | Robotiq successes (as failure) |
|---|---|---|---|---|
| down | 6 (0) | 9 (0) | 21 (0) | 8 (0) |
| free | 21 (0) | 9 (0) | 13 (0) | 17 (0) |
| closing | 15 (**4**) | 14 (0) | 5 (0) | 25 (0) |
| tilt | 21 (0) | 7 (**4**) | 8 (0) | 21 (0) |
| yaw | 21 (0) | 8 (0) | 8 (0) | 22 (0) |

By v2 class: `lost_during_load` 98/98 detected, `lost_during_grasp` 7/7,
`excessive_displacement` 30/34 (the 4 misses below), `retained` 136/140.

Valid failures came from all 30 objects (1 to 10 per object; the largest,
Robotiq `sph_s040_h040_m0100_f080`, 10). Counted with the cap of 4 per
object: 100 (Franka 60, Robotiq 40).

### 11.2 Disagreements and their physical explanation

All 8 disagreements are Franka; Robotiq has none.

**False successes (unsafe direction): Franka, push of 40 N along the
closing axis.** On 4 objects (`box_s050_h050_m0080_f050`,
`cyl_s060_h060_m0050_f100`, `cyl_s060_h060_m0250_f100`, `cylinder_d70`)
the push moved the object 9.9 to 20.6 mm along the closing axis (y) and
less than 0.2 mm along x and z (evaluator trajectory); v2 labels them
`excessive_displacement` (load displacement 9.3 to 15.5 mm, above 5 mm).
The beams saw 0.3 to 0.6 mm (bottom) and 0.1 to 4.0 mm (side), below the
5 mm tolerance, so the bench said success. Neither beam is aligned with the closing axis.
The bottom beam measures the vertical distance to the object's underside, which a
horizontal translation of a flat-bottomed object does not change. The side
beam lies along the free axis. A cylinder moving across it by d changes
its range only by r - sqrt(r^2 - d^2): 2.3 to 4.0 mm here for 10 to 15 mm
of motion. For a box face it changes nothing (0.1 mm). **Motion along the
closing axis is not observable with this beam layout.** This is a
systematic, geometric blind spot, not noise. The Franka's closing-axis
pushes moved objects without dropping them; the Robotiq's moved them
less or dropped them, which both beams see, so the Robotiq does not show
it here. Nothing in the beam geometry rules out the same blind spot on
the Robotiq.

**False failures (conservative direction): Franka, tilting torque of
0.25 N m.** On 4 objects (`box_s030_h050_m0080_f100`,
`cyl_s025_h060_m0050_f100`, `cyl_s060_h060_m0250_f100`, `cylinder_d70`)
the object rotated in the grasp while its centre moved at most 4.3 mm,
which v2, a criterion on the centre's translation, labels `retained`. The
bottom beam, 10 mm off the axis along the free axis, sees the underside
tilt: 9.1 to 16.5 mm, so the bench said failure. The two criteria
disagree on what retention means for a rotation. Neither is wrong about
the physics, and this error refuses a success; it never confirms one.

### 11.3 Injected faults (separate from natural failures)

*Occluder* (a 16 x 16 mm plate on one beam 60 mm from its emitter, in its
own launch; 3 objects per gripper and beam, the reference load and the
failing downward pull): 24 runs. With the plate the bench's verdicts
matched the reference (6 failures detected, 18 successes), because the
plate's fixed range moves with nothing. **All 24 failed the beam-path
check** (`bench-beam-path/1`: the reference range differs from the range
the declared object predicts), so the 18 bench successes are refused
before they could confirm anything. On the 285 natural grasps, the check
passed for every trial (largest residual 0.17 mm bottom, 0.13 mm side).

*Offline faults* (the recorded observations modified, the criterion
rerun; 285 natural grasps each): no fault turned any verdict into a
success and none produced a false success. Missing beams, observation
cuts at support removal or load end, an outage at load start, a side
outage at support removal, observations delivered 0.5 s late, a wrong
calibration version, and observations uncalibrated after support removal
turned every success into **unknown**. Failures stayed failure where the
failure was observed before the fault, otherwise unknown. The two
simulated occlusions during the load (the beam reading a fixed 59 mm)
turned every success into failure, which is a conservative outcome.

### 11.4 Latency and gaps

- Failure decision after support removal: median 0.094 s, maximum 1.20 s
  (145 failures).
- Bench failure onset relative to the evaluator's: median +0.010 s,
  range -0.040 to +0.312 s (141).
- Delivery delay, worst per trial: median 0.022 s, maximum 0.188 s.
- A success is available at the trial's end plus the delivery delay.
- Largest gap between valid samples: at most 0.040 s in every success.
  Gaps up to 1.68 s occur only in failures, after the object left the
  beam and the rangefinder returned no range. They are what a drop looks
  like, not an observation fault.

### 11.5 Unobservable conditions

- Motion along the closing axis (both grippers' beam layouts): the cause
  of every false success.
- Rotation about the closing axis that leaves the centre in place: reported
  as failure by the bottom beam. Rotation about the vertical (yaw):
  failures were detected (29/29) because the yaw loads also moved or
  dropped the objects. A pure yaw of a round object would not be seen.
- Nothing is observable with an empty hand (empty closures: unknown).
- An obstruction that stays still (occluder) is not distinguishable from
  a held object by the criterion; only the beam-path check refuses it.

### 11.6 Scope of these results

Simulation only: rendered physics, a modelled rangefinder with the noise
and dropouts of `bench-laser-model`, the 15 development objects per
gripper, repetition 0. No accuracy claim about physical sensors follows.


## 12. Authorisation assessment (05C C06): not authorised

`authorisation_assessment.py --c08 results/outcome_sensing/validation`
applied the gates of section 10.5, unchanged, to the targeted validation
and the reconciled C08 counts (`authorisation_assessment.json`):

| gate | result | evidence |
|---|---|---|
| G1 failures | pass | 100 counted valid failures (cap 4 per object): Franka 60, Robotiq 40; 139 raw, from all 30 objects |
| G2 false success | **fail** | 4 of 139 valid failures confirmed as success (2.9 %, exact 95 % 0.8 to 7.2 %); Franka 4/84, Robotiq 0/55 |
| G3 invalid and missing data | pass | no offline fault produced or created a success; all 24 occluder runs failed the beam-path check; all 6 empty closures unknown; 6 invalid evaluations reported apart |
| G4 successes | pass | pooled 243/249 = 97.6 % (94.8 to 99.1 %); targeted 136/140, C08 107/109 |
| G5 systematic misclassification | **fail** | one unsafe cluster: Franka `closing_40n`, 4 trials, explained (section 11.2) but not resolved: the beam layout cannot observe closing-axis motion |
| G6 leakage | pass | no evaluator field in the bench records; evaluator files apart; the monitor subscribes the bench topics only |

**Decision: `task:bench_laser_monitor` with criterion
`bench-laser-retention/1` is not authorised as a confirmation source,
for any gripper or scenario.** No threshold, tolerance, beam, criterion
or gate was changed after the results; nothing was tuned against this
data.

A narrower scope chosen after the results (Robotiq only) is not
authorised either. Its 40 counted failures are below G1's 60. Its beams
have the same closing-axis blind spot, which the Robotiq's perturbations
here happened not to expose. And choosing the scope from the validation's
results would be tuning against them.

**Blocker.** A retention confirmation must see the object's motion in
every direction the task can push it. With two beams (vertical, and
horizontal along the free axis), translation along the closing axis is
unobservable, and on the Franka a 40 N closing-axis push moves objects
10 to 21 mm without dropping them. Removing the blocker needs a change
of sensing, for example a beam or other measurement along the closing
axis, followed by a new declared validation on new trials. It cannot
come from a change of threshold. That is a design decision for the
project owner and is outside 05C.

**Consequences in 05C.** No source is authorised, so:
- C09 and C10 (the authorisation policy and its tests) are not
  implemented;
- the collection pilot and the full 600-trial collection (C12, C13) do
  not run;
- there is no history for C14 to C16 to analyse or freeze;
- no confirmation of any kind enters an experience database.

Work that does not depend on the authorisation continues: the operator
pilot package and the collection configuration.

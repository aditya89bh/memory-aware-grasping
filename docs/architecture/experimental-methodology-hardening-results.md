# Experimental methodology and engineering hardening: results

Engineering assignment 03D ("Experimental Methodology and Engineering
Hardening"), branch `engineering/experimental-methodology-hardening`.

This page is a results record, **not** an architecture specification. It
records what was built, what was measured and what is still open.

- Every number comes from the simulation: the MuJoCo models through ROS 2,
  or their headless replica. **None is a claim about the real Franka hand or
  Robotiq 2F-85, and nothing here is a physical safety guarantee.**
- No adaptive control, experience memory or retrieval was implemented. The
  frozen conventional profiles are unchanged and still reproduce. No new
  signal was exposed to application controllers; evaluator information is
  kept out of application records.
- The reserved evaluation split was not run. Criterion v1 and scenario v1,
  and every 03C result, are unchanged; v2 results are separate files.

## Branch dependency

Based on `engineering/experimental-infrastructure` at `ad706e1`
(assignment 03C), which depends on the unmerged branches listed in
[experimental-infrastructure-results.md](experimental-infrastructure-results.md).
Nothing was merged into `main`, and the research branch was not touched.

## Summary

| Part | Outcome |
|---|---|
| A. Criterion v2 | implemented beside v1; phase-by-phase classes; the 7 falsely retained 03C trials are no longer retained |
| B. Scenario stability | damped anchored removable support; stability study; scenario v2 with documented exclusions; reserved split not run |
| C. Headless against ROS 2 | timelines measured; PI integral ruled out; support and marginal grasps explain most disagreements; **ROS 2 is the authoritative path**, headless for preliminary development only |
| D. Controller-level stop | experimental prototype measured; **not reliable**, stays unsupported; blocker documented |
| E. Observation and execution | observations audited; controller topics classified; a gateway stall under load fixed; no new signal exposed |
| F. Validation | see section F |

## A. Retention criterion v2

### Why v1 had to change

Criterion v1 (`evaluator-retention/1`) labels a trial retained if the
object moves at most 5 mm during the 1 s load window. It does not look at
the object before the load. In 03C, seven ROS 2 trials were labelled
retained after the object had already fallen 146 to 187 mm: it lay on the
floor, and a downward load cannot move an object on the floor.

### Definition

`grasping_simulation.evaluation` keeps v1 unchanged and adds criterion v2
(`evaluator-retention/2`; `RetentionCriteriaV2`, `classify_retention_v2`,
`EvaluationRecordV2`). The evaluator measures each phase of the trial:

| Measurement | Phase |
|---|---|
| `placement_error_m` | rest pose (after the 0.5 s settle) from the commanded placement |
| `placement_tilt_deg` | angle of the object's axis from vertical at rest |
| `rest_motion_m` | largest motion during the settle (from 0.1 s after the reset) |
| `grasp_displacement_m` | rest to held (support still in place) |
| `removal_displacement_m` | held to the start of the load (support removed) |
| `load_displacement_m` | over the load window (v1's measurement) |
| `post_load_displacement_m` | load start to 0.5 s after the wrench ends |
| `load_applied`, `load_window_s` | the simulator accepted the load; measured window |

The first failing check, in trial order, decides the classification:

1. **invalid evaluation**: a measurement is missing or not finite, the load
   was not applied, or the measured window is shorter than 95 % of 1 s;
2. **invalid placement**: placement error above 1 mm, tilt above 2 degrees,
   or rest motion above 0.5 mm;
3. **lost during grasp / support removal / load**: that phase's
   displacement above 50 mm (the post-load displacement counts as the load
   phase);
4. **excessive displacement**: a phase displacement above its tolerance,
   5 mm for grasp, removal and load (the load tolerance is v1's threshold);
5. **retained** otherwise.

An object that fell before the load is therefore never retained: it is an
invalid placement if it was already moving before the grasp, and lost
during the grasp otherwise.

### Thresholds and their justification

Set from the 03C ROS 2 **development split** records only (408 trials),
each in a gap of the measured distribution:

| Threshold | Value | Evidence (development split, 03C) |
|---|---|---|
| placement error | 1 mm | stable objects rest within 0.76 mm of the placement (the 0.76 mm are a sphere already rolling on the free support); tipping capsules at 1.27 mm and more. Nothing in between |
| tilt | 2 degrees | stable objects tilt at most 0.17 degrees on the anchored support over 2 s (stability study); falling capsules pass 2 degrees within about 1 s |
| rest motion | 0.5 mm | stable placements move at most 0.37 mm in 2 s on the anchored support; unstable ones exceed 1 mm within 1 s |
| grasp, removal displacement | 5 mm | 360 of 408 grasp displacements are at most 3 mm, none between 3 and 5 mm; removal drift at most 2 mm in 404 of 408 |
| load displacement | 5 mm | v1's threshold; 362 values at most 2 mm, none between 2 and 5 mm |
| lost | 50 mm | grasp displacements fall into at most 22 mm (a held object pushed by the fingers) and at least 76 mm (dropped); nothing between |

The 0.5 s post-load observation and the 95 % window are choices, not
measurements: the post-load phase covers a slip that starts as the load
ends, and 03C's shortest measured window was 0.982 s.

### Retrospective reclassification of 03C

`benchmarks/ros_retention/reclassify.py` classifies the 624 v1 ROS 2
records with v2 (rule `evaluator-retention/2-retrospective`); the tilt,
rest-motion and post-load checks are skipped, as v1 did not measure them.
The v1 file is only read. Results:
`results/ros_retention/criterion_v2_retrospective/`.

| v1 label | v2 classification | development | validation |
|---|---|---:|---:|
| retained | retained | 345 | 179 |
| retained | excessive displacement | 12 | 0 |
| retained | invalid placement | 5 | 2 |
| retained | lost during grasp | 0 | 1 |
| not retained | invalid placement | 27 | 14 |
| not retained | lost during load | 13 | 7 |
| not retained | excessive displacement | 2 | 12 |
| not retained | lost during grasp | 4 | 1 |

All **seven falsely retained trials** of 03C are no longer retained: the
six capsule trials are invalid placements (placement error 2.5 to 4.1 mm:
the capsule was already tipping before the grasp) and
`robotiq_2f85-cyl_s025_h060_m0050_f050-r0-down_2n5` is lost during the
grasp (146 mm). So is the partly tipped
`franka_hand-cap_s030_h070_m0100_f100-r2-down_5n` (invalid placement,
3.5 mm). The twelve Robotiq `sph_s040` trials held after a 21.6 mm
displacement during the grasp become excessive displacement (the v2 runs
below show the fingers lift the sphere 21.4 mm). No trial became retained.

## B. Scenario stability and scenario v2

### Supports

The 03C ROS 2 evaluation stood the object on a **free** removable support
(a 1 kg free body on the floor); the headless evaluation on a **static**
pedestal whose collisions are disabled for the load.
`benchmarks/scenario_stability/stability.py` places every development and
validation object at each scenario placement (gripper open and idle) and
records its motion and tilt for 2 s on three supports
(`results/scenario_stability/stability.json`, 156 placements each):

| Support | stable | unstable |
|---|---:|---|
| static pedestal | 156 | none within 2 s |
| free support (v1) | 112 | upright capsules and the sphere fall at the offset placements; 28 others move 0.5 to 2.1 mm as the support sinks about 0.15 mm into the floor and tilts |
| anchored support (v2) | 144 | only the 12 offset placements of the upright capsules |

The **anchored support** (`scenes.SUPPORTS`, `support:=anchored`) is the
same removable free body with gravity compensation, joint damping of
10^4 N s/m (N m s for rotation) and a 10 kg joint armature: a 2.5 N contact
force moves it at 0.25 mm/s, and the evaluator removes it with the same
service. On it, stable placements move at most 0.36 mm and tilt at most
0.48 degrees in 2 s (`results/scenario_stability/stability.json`).

The first anchored design relied on inertia alone (armature 1000, no
damping; commit `fe0a975`). It passed the stability study (at most
0.37 mm, 0.17 degrees), but in the first v2 ROS run 8 Franka trials threw
the object 0.16 to 4.5 m during the grasp. Traced headless on
`cyl_s040_h060_m0050_f050 r0`, finger contact slowly accelerated the
support, which kept its momentum and kicked the object out (steady hold
until 0.80 s, then the fingers driven to 0.0605 m, beyond the 0.04 m joint
limit). Damping stores no energy: with it (commit `8e9ae1e`) that headless
trial holds, no Franka trial in the aligned headless sweep loses its
object during the grasp, and
`test_anchored_support_stores_no_momentum_from_a_push` fails for the old
design (4.6 mm/s residual speed) and passes for the new one. That first v2
run is superseded and kept for the record
(`results/ros_retention/v2_superseded_inertial_support/`).

**Damping did not remove the ejections in ROS 2.** In ROS 2 the nominal
placement (repetition 0) of that light, low-friction cylinder is still
ejected during the closing in some trials, at several m/s, the fingers
ending crossed (aperture -0.02 to -0.027 m). Only that object and only its
nominal placement were affected. Repeated runs of its group, each
repetition-0 trial counted:

| Support (ROS 2) | repetition-0 trials ejected |
|---|---:|
| free, 1 kg (scenario v1) | 0 of 8 (and none in the 552 trials of 03C) |
| damped 10^4, gravity-compensated (committed) | 6 of 12 |
| damped 10^4, not gravity-compensated | 6 of 8 |
| free, 20 kg | 1 of 8 |
| damped 10^5, gravity-compensated, no floor contact | 5 of 8 |

Every support that resists the object's push (by damping, inertia or
mass) produces it; whether the support touches the floor does not matter;
the same trials run headless do not. The mechanism inside the ROS 2 loop
could not be isolated (the evaluator observes only the object's pose and
the actuators). The damped support is kept: it is the only one that is both
stable at the offset placements and ejection-free headless. Instead, the
evaluator now recognises the failure (commit `e280cbd`): criterion v2
records the object's **peak speed between the rest and the held pose** and
classifies a trial above **2.5 m/s** as `invalid_evaluation` (non-physical
simulation). An object dropped from the highest grasp point reaches
1.8 m/s; normal development grasps peak at 0.13 m/s, the ejections at 3.3
to 6.6 m/s and more. Such a trial is reported, never counted as a gripping
success or failure.

**Upright capsules have no stable rest pose off centre.** Balanced on a
hemispherical end, every capsule at a scenario offset (0.5 to 2.1 mm) fell
within 2 s on the anchored support and within 4 s on the static pedestal.
These are unstable initial conditions, not gripping failures. On the static
pedestal they survive the first 2 s only because the divergence from the
balance point starts slowly.

### Scenario v2

`config/experimental_scenarios_v2.yaml` (schema `experimental-scenarios/2`)
keeps v1's object library (same manifest SHA-256), split assignment,
grippers, placements and loads, and changes:

- `support: anchored`;
- `retention_rule: evaluator-retention/2` with the v2 thresholds;
- `exclusions`: the four upright capsules keep their splits but get no
  scenarios.

**Selection bias.** v2 retention results cover no object without a stable
upright rest pose: 4 of 33 objects (2 of 17 development, 1 of 9
validation, 1 of 7 reserved) and the only objects with a rounded end. They
say nothing about grasping objects that are already moving. The reserved
capsule (`cap_s030_h060_m0100_f100`) was excluded **without being run**,
on the evidence of the same-shaped validation capsule. v1 and its default
are unchanged, so the v1 benchmarks reproduce.

Criterion v2 also rejects **non-physical grasps** (commit `b5da895`):
the peak speed alone missed ejections that peaked at 1.6 to 2.25 m/s, but
in all of them a finger joint went far past its range. The evaluator
therefore also records, from the evaluator-only actuator states
(`/evaluator/mujoco_actuators_states`), the largest excursion of each
interface joint beyond its range between rest and held, as a fraction of
the range; above **0.1** the trial is `invalid_evaluation`. Neither
measurement is visible to the application.

### Corrected development and validation results (scenario v2, ROS 2)

`benchmarks/ros_retention/measure.py --scenarios v2`, development and
validation splits, the frozen conventional profiles
(`profiles_sha256 75ba576b...`), damped anchored support
(`results/ros_retention/v2_development_validation/`, 552 trials, no
harness problems). Each trial is classified by v1 and v2 into separate
files (`evaluation_v1.jsonl`, `evaluation_v2.jsonl`).

| Gripper | split | retained | excessive displacement | lost during grasp | lost during load | invalid evaluation |
|---|---|---:|---:|---:|---:|---:|
| Franka hand | development | 164 | 0 | 0 | 11 | 5 |
| Franka hand | validation | 89 | 0 | 0 | 6 | 1 |
| Robotiq 2F-85 | development | 157 | 18 | 1 | 0 | 4 |
| Robotiq 2F-85 | validation | 75 | 13 | 1 | 4 | 3 |

No trial was an invalid placement or lost during support removal.

- **Invalid evaluations (13).** Franka: `cyl_s040_h060_m0050_f050` r0
  lateral; `cyl_s040_h060_m0250_f050` r0 down_2n5, down_10n, lateral;
  `cyl_s040_h060_m0250_f100` r0 down_10n; `diag_s030_h050_m0100_f080` r2
  down_10n (peak speed 3.8 to 5.7 m/s, or joint excursion 0.87 and 1.13
  of the range). Robotiq: `cyl_s025_h060_m0050_f100` r0 and r2,
  `cyl_s025_h060_m0050_f050` r0 (2.57 to 14.0 m/s). They are neither
  successes nor failures of the gripper.
- **Excessive displacement (31, Robotiq only)**: the sphere
  `sph_s040_h040_m0100_f080` lifted 21.4 mm by the closing fingers (12
  trials); the small cylinders (`cyl_s025`, 17 trials) slipping 31 to
  43 mm under the load or 6 mm in the grasp; and two
  `cyl_s040_h060_m0050_f100` r2 grasps displaced 5.13 and 5.15 mm, at
  the threshold.
- v1 against v2 on the same 552 trials: 485 retained by both; 17 retained
  by v1 are excessive displacement and 2 invalid evaluations under v2; of
  the 67 v1 not retained, 21 are lost during load, 14 excessive
  displacement, 11 invalid evaluations and 2 lost during grasp.

The first v2 run, with the inertia-only support, is superseded and kept
unchanged in `results/ros_retention/v2_superseded_inertial_support/`
(`SUPERSEDED.md` says why). 03C's v1 files are unchanged.

## C. Headless against ROS 2

### Timelines

`benchmarks/headless_vs_ros/timeline.py` times every phase of the ROS 2
trial in simulation time (from the evaluator's object odometry stamps)
and computes the aligned headless trial's phases from its fixed
durations: development scenarios, v2, `down_5n`, one repetition, 15
trials per gripper (`results/headless_vs_ros/timeline/`).

| Phase (simulation time) | Franka ROS 2 | Franka headless | Robotiq ROS 2 | Robotiq headless |
|---|---|---|---|---|
| settle | 0.50 s | 0.50 s | 0.50-0.51 s | 0.50 s |
| application trial (open and grasp through the gateway) / headless closing and outcome window | 2.52-3.01 s (median 2.72) | 1.3-1.4 s | 2.76-3.72 s (median 2.91) | 1.35-1.51 s |
| end of grasp to load start | 0.01-0.02 s | 0 | 0.01-0.02 s | 0 |
| load (window and margin) | evaluator | 1.2 s | evaluator | 1.2 s |

The load follows the grasp almost at once in both paths. The difference
is the application's trial: in ROS 2 it also opens the gripper first and
waits for the gateway's settle check and the application's own outcome
window, so the object is held about **1.3 s longer** before the load (and
the controller's effort is sustained that much longer).

### PI integral and sustained effort

At the moment the load is applied, both grippers' actuators are at their
effort limit in both paths: the position error to the closing target is
far larger than the clamp allows (Robotiq: 150 N m/rad times 0.2 rad
against a 2.5 N m clamp). With conditional integration the integral stops
growing as soon as the output saturates, and it stays at **0.043 N m** for
the Robotiq trials. Setting it to zero at the start of the load changes no
outcome (`results/headless_vs_ros/sensitivity.json`, 7 of 7 identical).
Neither the accumulated integral nor how long the effort was sustained
explains a difference in retention.

### The 14 Robotiq disagreements

`benchmarks/headless_vs_ros/sensitivity.py` re-runs headless the 7 of the
14 that use **development** objects (`cyl_s025_h060_m0050_f100`,
`cyl_s040_h060_m0050_f100`; the 7 with validation objects were not used
for experiments), varying one condition at a time:

| Scenario (v1) | static pedestal | free support | anchored support |
|---|---:|---:|---:|
| cyl_s025 m0050 f100 r1 down_5n | 3/13 | 13/13 | 13/13 |
| cyl_s025 m0050 f100 r1 down_2n5 | 5/13 | 13/13 | 13/13 |
| cyl_s025 m0050 f100 r2 down_5n | 7/13 | 10/13 | 0/13 |
| cyl_s025 m0050 f100 r2 down_2n5 | 7/13 | 13/13 | 0/13 |
| cyl_s025 m0050 f100 r2 down_10n | 0/13 | 0/13 | 0/13 |
| cyl_s040 m0050 f100 r2 down_5n | 0/13 | 13/13 | 13/13 |
| cyl_s040 m0050 f100 r2 down_10n | 0/13 | 13/13 | 13/13 |

(Retained at how many of 13 hold times, 0 to 3 s extra before the load.
The anchored column was rerun with the damped support, commit `23a0f53`;
with the first, inertia-only support it read 0/13 for the two r1
scenarios.)

- **The support decides, not the timeline.** With the free support of the
  03C ROS 2 evaluation, the headless trial is retained in 6 of the 7
  scenarios at 10 to 13 of the 13 hold times, as ROS 2 found; on the
  static pedestal of the headless evaluation, at 0 to 7. The fingers never
  touch the support (0 N finger-pedestal contact force in every
  development scenario); the support's mobility changes how the object
  seats while the pads close.
- **The small cylinders are a marginal grasp.** On the static pedestal,
  and for the r2 placement also on the anchored support, the Robotiq's pinch on `cyl_s025` can lose the cylinder with no
  load at all: in one traced trial the cylinder squeezed out of the pads
  1.1 s into the hold. The outcome changes with hold time (3 to 7 of 13 on
  the static pedestal), so neither path's single label for these
  scenarios is robust.
- `r2-down_10n` is lost in every condition, headless; ROS 2 held it in
  03C. That one disagreement is not explained.

### Aligned comparison and decision

`benchmarks/ros_retention/headless.py --scenarios v2` runs the same 552
trials headless on the same anchored support, classified by v2
(`headless_v2.jsonl`); `compare_v2.py` joins them
(`comparison_v2.json`).

| Gripper | headless retained | excessive | lost during grasp | lost during load | invalid |
|---|---:|---:|---:|---:|---:|
| Franka hand | 258 | 0 | 0 | 18 | 0 |
| Robotiq 2F-85 | 234 | 17 | 4 | 13 | 8 |

The two paths agree on retained or not in **541 of 552** trials and on
the exact class in 522. The 11 retention disagreements are: 5 Franka
trials that are non-physical in ROS 2 and retained headless (the
ejection above, which occurs only in ROS 2); 2 Robotiq `cyl_s040` grasps
displaced 5.13 and 5.15 mm in ROS 2 (at the 5 mm tolerance); and 4
Robotiq `cyl_s025` trials, the marginal pinch, which disagree in both
directions, including one headless ejection at 14.3 m/s.

**Decision.** The headless replica reproduces the ROS 2 outcome closely
enough for **preliminary development only** (fast sweeps, debugging,
regression checks of the evaluator). It is not equivalent: it runs a
shorter trial, never produces the ROS 2 ejection, and differs on the
marginal Robotiq pinch. **The complete ROS 2 and MuJoCo loop is the
authoritative path** for every subsequent policy comparison, as the
assignment requires, and scenario results should be reported with several
repetitions near marginal grasps.

## D. Controller-level stop

An **experimental, unsupported** stop prototype was built and measured
(`grasping_simulation/experimental_stop.py`, launch argument
`experimental_stop:=true`, force_pid only). It is not exposed as an
operation: no application component, session or gateway interface uses it,
and `test_observation_boundary` keeps application code from importing it.
**No physical safety guarantee is claimed.**

**Mechanism.** The simulation also loads `gripper_stop_controller`
(`position_controllers/JointGroupPositionController`) inactive. A stop is a
strict controller switch, in one controller-manager cycle, from the
trajectory controller to it:

- joint_trajectory_controller's `on_deactivate` aborts the active goal and
  leaves its **last reference** in the position command interface;
- the stop controller writes nothing until it receives a command, so that
  reference stays commanded, and mujoco_ros2_control's position PID (not
  reset by the switch) keeps tracking it within the effort limit.

So the reference is captured inside the control loop, at the cycle
boundary, but it is the trajectory controller's reference, **not the
measured position**. The servo actuation cannot be stopped this way (its
controller hands the goal position to the MuJoCo servo, with no ramp to
interrupt).

**Measurements** (`benchmarks/controller_stop/stop.py`,
`results/controller_stop/stop.jsonl`; development object `cylinder_d30`,
frozen grasp command, 3 repetitions per case; joint travel in native units:
Franka finger joint in m, Robotiq driver joint in rad):

| | Franka free | Franka contact | Franka loaded | Robotiq free | Robotiq contact | Robotiq loaded |
|---|---|---|---|---|---|---|
| switches succeeded | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |
| switch latency (wall clock) | 16-49 ms | 26-45 ms | 34-65 ms | 14-39 ms | 30-78 ms | 12-22 ms |
| simulation time until stopped | 0.30-0.35 s | 0.07 s, 0.62 s, not within 2 s | already still | 0-0.15 s | 0.01-0.02 s | already still |
| residual travel (closing) | 3.9-6.0 mm | none | none | 0.061-0.081 rad (1 of 3: none) | 0.0002-0.0013 rad | none |
| opening after the stop | none | **0.43-0.55 mm** (2 of 3 beyond the 0.5 mm settle tolerance) | none | 0.0007 rad in 1 of 3 | none | none |
| actuator force before -> after (MuJoCo actuator units) | ~0 -> 0 | -0.2 -> **-10** (limit) | -10 -> -10 | ~0 -> ~0 | ~0.1 -> **1.25** (limit) | 1.25 -> 1.25 |
| object displacement | - | <0.02 mm | 0.73 mm (under the 5 N load) | - | <0.05 mm | 0.28 mm (load) |
| interrupted gateway goal | aborted | aborted | (completed) | aborted | aborted | (completed) |
| gateway rejects goals after the resume for | 0.13-0.64 s | 0.55-0.60 s | 0.01-0.54 s | 0.01-0.64 s | 0.57-0.64 s | 0.04-0.08 s |

**Verdict: not reliable as a stop; it stays experimental and unsupported.**

- In free motion the joint does not stop where it is: it continues to the
  captured reference, which leads the measured position by the tracking
  lag (up to 6 mm per Franka finger, 0.08 rad on the Robotiq driver).
- At first contact the reference lies beyond the contact, so the actuator
  goes to its effort limit and squeezes; the Franka hand then **opened**
  by up to 0.55 mm, and in one repetition did not come to rest within 2 s.
- Holding a loaded grasp works: force and position are unchanged.
- After a resume, the gateway rejects goals for up to 0.64 s (it reads the
  controller states periodically); a supported stop would need the
  gateway to know about it.

**Blocker.** Stopping at the measured position needs a controller that, in
its update, latches the current state into its command on activation (or
on a stop request) and ramps the effort down; neither the installed
controllers nor mujoco_ros2_control provide it. Writing that controller (a
C++ ros2_control plugin) is a new component requiring architecture
approval, and was not done.

## E. Observation and execution reliability

### Observation validity

`benchmarks/observation_audit/audit.py` audits the observations an
application recorded (application records only). On the 03C ROS 2 records
(`results/observation_audit/application_audit.json`):

| | Franka hand | Robotiq 2F-85 |
|---|---|---|
| aperture observations | 6552 | 6550 |
| outside the nominal range | 462 (in 22 trials), down to **-1.26 mm** | 0 |
| final command observations outside | 24 | 0 |
| stamps going backwards / repeated | 0 / 0 | 0 / 2 |
| observation age, median / p99 / max | 4 / 10 / 14 ms | 4 / 10 / 18 ms |
| simulation real-time factor, median / 1st percentile | 0.996 / 0.84 | 0.995 / 0.97 |

- **Negative Franka apertures** occur only in the 22 trials where an
  upright capsule fell and the fingers closed on nothing: under the 20 N
  effort the finger joint is pushed up to 0.63 mm past its lower limit
  (MuJoCo's soft joint limit). The value is the simulator's actual joint
  position, not a conversion error; as an aperture it is meaningless. The
  application records it as `measured`. Scenario v2 excludes the capsules,
  so the v2 runs should not produce it (checked below).
- **Joint limits.** The Robotiq aperture never leaves its range because
  the calibrated driver-to-aperture mapping saturates: a fully closed
  driver reads exactly 0 mm, which hides how far past contact the driver
  went.
- **Timestamps** are consistent: observation stamps never go backwards
  within a trial. Two Robotiq observations repeated a stamp (the
  application read the same sample twice).
- **Simulation clock lag.** Observations are 4 ms old at the median and at
  most 18 ms: under two controller cycles. Simulation time ran at 0.996 of
  real time at the median, but at times at 0.84 (Franka), which is when
  wall-clock deadlines become tight (below).

### Observation validity in the v2 run

The same audit on the v2 application records
(`results/observation_audit/v2_development_validation/application_audit.json`,
5796 observations per gripper):

- Franka apertures leave the nominal range in **5 trials only**, from
  -26.9 to 69.2 mm, and all 5 are the non-physical ejections that v2
  classifies as invalid evaluations. With the capsules excluded, no
  valid trial produced an out-of-range aperture.
- Robotiq: none out of range (the saturating mapping, as above); 2
  repeated stamps.
- Observation age: median 4 ms (Franka) and 6 ms (Robotiq), p99 10 ms,
  max 28 ms. Real-time factor median 0.996, 1st percentile 0.88 (Franka)
  and 0.92 (Robotiq).

The application still records such values as `measured`; no new
validity signal was exposed to application controllers. Whether the
adapters should flag a reading outside the joint range is an
architecture decision (recommendations).

### Controller and introspection topics

Classified field by field in
[sensing-audit.md](../simulation/sensing-audit.md#other-signals-on-the-graph-classified-in-assignment-03d):
`controller_state` carries the commanded reference, the measured position,
the **exact simulator joint velocity** (not published on `/joint_states`)
and their error; the controller-manager introspection topics carry the
same state and command interface values and controller internals. The
external-wrench plugin's `wrench_markers` showed the evaluator's loads on
a non-evaluator topic; it is now remapped to `/evaluator/wrench_markers`.
No application component subscribes to any of them (checked in every
retention run, `run.json`).

### Execution under load

- **Gateway stall fixed** (commit `884085e`). The gateway learns which
  controllers are active by polling `list_controllers` every 0.2 s, with
  one request in flight. Under load one response was lost: the request
  stayed pending forever, the gateway never became ready, and a timeline
  run hung. A request unanswered for 1 s is now withdrawn
  (`remove_pending_request`), counted, logged as a warning and resent; a
  late answer to a withdrawn request is ignored. Unit-tested
  (`test_gateway_status.py`, 3 tests); `test_readiness_ros`,
  `test_gateway_ros` and `test_controller_deactivation_ros` pass. No
  deadline or safety check changed.
- **Deadline test diagnostic** (commit `34b391e`). The execution-deadline
  test of `test_session_lifecycle_ros` now reports how much simulation
  time passed when its "moved and stopped short" assertion fails, so a
  host stall is told apart from a goal that did not move. The assertion
  is unchanged.
- **Repeated under CPU load.** Five runs each with two busy processes on
  4 CPUs: `test_session_lifecycle_ros`, `test_hold_ros`,
  `test_deadlines_ros`, `test_command_deadlines_ros`: 20 of 20 passed.
- The stop benchmark found that the gateway rejects goals for up to
  0.64 s after a controller switch, because it learns of the switch only
  from its next status poll (section D). This is reported, not hidden.


## F. Validation

- **Lint and types**: ruff, ruff format, mypy (strict) and ament flake8
  clean on every commit.
- **Full workspace test** (`colcon build --symlink-install`, then
  `colcon test`, on 4 CPUs): **1720 tests, 0 errors, 0 failures, 7
  skipped**, at commit `34b391e`.
- **Repeated launch tests under load**: 20 of 20 (section E).
- **The frozen baseline reproduces**: `tune.py` for the development and
  held-out splits and `compare.py` reproduce all four committed tuning
  files; `profiles_sha256 75ba576b...` is the same in the `run.json` of
  every ROS 2 run of this assignment.
- **Corrected development experiments**: the scenario v2 ROS 2 run
  (552 trials), the aligned headless run, their comparison, the
  timelines, the stability study and the sensitivity rerun (sections B
  and C). v1 and v2 results are in separate files.
- **Reserved split**: not run, by any benchmark.
- **CI (GitHub Actions)**: green on `23a0f53`; red on `34b391e` and on
  several earlier commits of this branch, as on 3 of the last 6 runs of
  the base branch. Each failure is a single wall-clock bound in a ROS 2
  launch test on the hosted runner, a different one each time:
  `test_cancellation_recovery_ros` (controller loss reported 1.32 and
  1.48 s after the switch against 1.0 s; an unconfirmed cancellation),
  `test_unconfirmed_cancel_ros` (5.21 s against 5.0 s), and in one run
  three others at once. `7d71302` failed and `23a0f53`, which changes
  only a results file, passed. The bounds were **not** loosened: they
  separate the gateway's cancel timeout (2 s) from its execution
  deadline (10 s), and loosening them would hide the failures they
  exist to catch. See the blockers.

## Remaining blockers

1. **The ROS 2 ejection is not explained.** With any support that resists
   the object (damped, heavy), some nominal-placement trials of
   `cyl_s040_h060_m0050_f050`, `cyl_s040_h060_m0250_*` and
   `diag_s030_h050_m0100_f080` (Franka) and of
   `cyl_s025` (Robotiq) are thrown at several m/s during the closing in
   ROS 2. The evaluator now detects and excludes them (invalid
   evaluation), but their cause inside the ROS 2 loop could not be
   isolated with the evaluator's observations. Until it is, 13 of 552
   v2 trials carry no gripping result.
2. **No reliable controller-level stop.** It needs a new ros2_control
   controller that latches the measured state (section D); that is a new
   component requiring architecture approval.
3. **`cyl_s025` on the Robotiq is a marginal grasp.** Its outcome depends
   on the hold time and the support, in both paths; single-repetition
   labels for it are not robust.
4. **`robotiq ... cyl_s025 ... r2-down_10n`** (03C) is lost in every
   headless condition but was held in ROS 2; not explained.
5. **CI is intermittently red** on wall-clock bounds of the ROS 2 launch
   tests on GitHub's hosted runners (section F); local runs, including
   repeated runs under load, pass. Making those tests independent of
   host speed (for example measuring in simulation time where the
   behaviour is simulated) needs a change to what the tests assert and
   is left for review.
6. Observations outside the joint range are recorded as `measured`;
   flagging them would change the application interface and needs
   architecture approval.

## Reproduction

With ROS 2 Jazzy and the workspace built and sourced, and the dev
virtualenv active. ROS 2 runs need a domain of their own.

Criterion v2 applied to the 03C records:

```bash
python benchmarks/ros_retention/reclassify.py results/ros_retention/development_validation/evaluation.jsonl --output results/ros_retention/criterion_v2_retrospective
```

Object stability at every placement (headless, about 30 s):

```bash
python benchmarks/scenario_stability/stability.py --output results/scenario_stability
```

Scenario v2 through ROS 2 (552 trials, about an hour on 4 CPUs) and
headless, then the comparison:

```bash
ROS_DOMAIN_ID=83 python benchmarks/ros_retention/measure.py --scenarios v2 --split development --split validation --output results/ros_retention/v2_development_validation
```

```bash
python benchmarks/ros_retention/headless.py --scenarios v2 --split development --split validation --output results/ros_retention/v2_development_validation
```

```bash
python benchmarks/ros_retention/compare_v2.py results/ros_retention/v2_development_validation
```

The Robotiq disagreement experiments (headless, development objects only):

```bash
python benchmarks/headless_vs_ros/sensitivity.py --output results/headless_vs_ros
```

The experimental stop measurements:

```bash
ROS_DOMAIN_ID=85 python benchmarks/controller_stop/stop.py --output results/controller_stop
```

The phase timelines (30 development trials):

```bash
ROS_DOMAIN_ID=86 python benchmarks/headless_vs_ros/timeline.py --load down_5n --repetitions 1 --output results/headless_vs_ros/timeline
```

The observation audit of the 03C and the v2 application records:

```bash
python benchmarks/observation_audit/audit.py results/ros_retention/development_validation/application.jsonl.gz --output results/observation_audit
```

```bash
python benchmarks/observation_audit/audit.py results/ros_retention/v2_development_validation/application.jsonl.gz --output results/observation_audit/v2_development_validation
```

The frozen baseline tuning, reproduced and compared with the committed
results:

```bash
python benchmarks/conventional_baseline_tuning/tune.py --split development --output /tmp/tune
```

```bash
python benchmarks/conventional_baseline_tuning/tune.py --split held_out --output /tmp/tune
```

```bash
python benchmarks/conventional_baseline_tuning/compare.py /tmp/tune
```

## Recommendations for the adaptive controller architecture

For the approved adaptive control and memory specifications; nothing of
this was implemented.

1. **Evaluate on the ROS 2 path with criterion v2 and scenario v2.**
   Report `invalid_evaluation` and `invalid_placement` separately and
   never count them as successes or failures of a policy; keep v1 only
   for continuity with 03C.
2. **Repeat scenarios.** Several labels sit at a threshold (5.13 mm
   against 5 mm) or change with a 0.25 s difference in hold time
   (`cyl_s025`); compare policies on repeated trials, not single labels.
3. **Do not learn from evaluator data.** Peak speed, joint excursion,
   object pose and the support state are evaluator-only; an adaptive
   controller must learn only from the application's observations and
   outcomes. `test_observation_boundary` and the `run.json`
   subscription checks should stay in every experiment.
4. **Account for the application's observation limits:** the Robotiq
   aperture saturates at 0 mm, Franka apertures can leave the range in
   non-physical trials, observations are up to 28 ms old, and simulated
   time can run at 0.88 of real time, so wall-clock deadlines are tighter
   than they appear.
5. **No stop is available to an adaptive controller.** If one is needed,
   the latching controller (blocker 2) must be designed and approved
   first, and the gateway must be told about it.
6. **Use the headless replica only for preliminary sweeps**, and confirm
   any result that matters through ROS 2.

## Commits

One engineering task per commit, in order, on
`engineering/experimental-methodology-hardening`:

| Commit | Task |
|---|---|
| `e4c80c7` | criterion v2 classification (A) |
| `958a2d2` | retrospective v2 reclassification of the 03C records (A) |
| `fe0a975` | anchored removable support, first (inertia-only) design (B) |
| `f7b8e66` | object stability study (B) |
| `bef5428` | scenario set v2 and exclusions (B) |
| `4f60407` | per-phase measurements in the ROS 2 harness (A, B) |
| `8d7670f` | Robotiq disagreement sensitivity study (C) |
| `d445602` | observation audit (E) |
| `3220863` | aligned headless v2 trial (C) |
| `7556914` | v2 comparison of ROS 2 and headless (C) |
| `8e9ae1e` | **additional**: damped support, replacing the design of `fe0a975` after the first v2 run (B) |
| `e280cbd` | **additional**: peak-speed validity check (A) |
| `3821fe0` | **additional**: peak speed in the headless trials (C) |
| `15efd63` | controller topic classification, wrench-marker remap (E) |
| `f595688` | experimental stop prototype (D) |
| `ce4efa2` | stop measurements (D) |
| `632f820` | **additional**: superseded first v2 run kept as a record (F) |
| `b5da895` | **additional**: joint-excursion validity check (A) |
| `a680348` | corrected ROS 2 v2 run (F) |
| `c46d7fb` | aligned headless v2 run and comparison (C, F) |
| `884085e` | **additional**: gateway status request resent after a lost response (E) |
| `7d71302` | phase timelines (C) |
| `23a0f53` | **additional**: sensitivity study rerun with the damped support (C) |
| `34b391e` | **additional**: simulation-time diagnostic in the deadline test (E) |
| this document | results record (F) |

No commits were skipped or combined. The commits marked additional were
not planned at the start: they correct or extend earlier commits after a
measurement showed a problem; each states its reason. The 03C results,
the first v2 run and the inertia-only sensitivity column remain in Git
history or in superseded directories; none was overwritten silently.

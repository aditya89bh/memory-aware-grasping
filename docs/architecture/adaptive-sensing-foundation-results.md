# Sensing and adaptive control foundations: results

Engineering assignment 04A ("Sensing and Adaptive Control Foundations"),
branch `engineering/adaptive-sensing-foundation`.

This page is a results record, **not** an architecture specification. It
records what was built, what was measured and what is still open.

- Every number comes from the simulation: the MuJoCo models through ROS 2,
  or their headless replica. **None is a claim about the real Franka hand
  or Robotiq 2F-85, and nothing here is a physical safety guarantee.**
- No experience memory, retrieval, cross-gripper transfer or adaptive
  controller was implemented. The frozen conventional profiles are
  unchanged and still reproduce (section G).
- Every sensing and adjustment prototype is experimental, **disabled by
  default** and outside the production controller inputs.
  `test_observation_boundary` keeps application code away from them.
  Evaluator information (contact forces, object pose, criterion labels)
  was used only offline, to score the prototypes.
- Only development scenarios were used. The reserved evaluation split was
  not run. Criterion v2 and every earlier result are unchanged.

## Branch

Based on `engineering/experimental-methodology-hardening` at `f640e7e`
(assignment 03D). Nothing was merged into `main`, and the research branch
was not touched.

## Summary

| Part | Outcome |
|---|---|
| A. Observation validity | new reading status `out_of_range`. Franka finger travel past the soft closed limit is no longer reported as a valid reading. The Robotiq "saturation" is the pads touching each other, inside the joint range |
| B. Sensing prototypes | signal catalogue (stock, estimated, instrumented, privileged); velocity estimators; stall, velocity and status detectors; instrumented MuJoCo fingertip touch sensors. All off by default |
| C. Contact and slip | **contact**: a 50 ms position stall or a velocity drop, gated at the closed stop, detects every development contact with no false alarm. **Slip**: no stock signal detects it reliably; losses are detected |
| D. Retention evidence | "fingers short of the closed stop after the load" matches criterion v2 on 363 of 364 scored development trials and empty closures. Nothing seen before the load predicts the load result |
| E. Adaptive execution | effort can be changed mid-grasp. Raising it by a new gateway goal **first lowers the force**; the experimental clamp adjustment does not. Speed can be changed by a new goal. Nothing is advertised as supported |
| F. CI | `4 != 5`: a **gateway race**, fixed. `6 != 5`: **runner scheduling** (the controller manager stalled for 2.9 s), not changed. Other 03D failures: scheduling and an apt mirror |
| G. Validation | see section G |

## A. Observation validity

### Findings

**Franka hand.** The finger joint limit in the model is soft.
`benchmarks/observation_validity/stops.py`
(`results/observation_validity/stops.json`) drives each actuated joint
against its stops with a constant actuator output for 2 s. The table shows
the distance per finger beyond the joint range, in mm:

| Output | Closing | Opening |
|---|---|---|
| 5 N | 0.02 | 0.60 |
| 20 N (frozen grasp effort) | 13.7 | 1.74 |
| 50 N | 24.6 | 4.35 |
| 100 N | 25.0 | 8.70 |

Under position control (the gateway), empty closures end at most 0.65 mm
per finger below 0 (03C). Non-physical trials reached 5.7 mm or more
(03D). After every development object loss under the 20 N grasp, the
fingers ended 8.4–9.9 mm per finger past the closed stop, with the two
pads interpenetrating: the touch sensors read 300–700 N (section D).

**Robotiq 2F-85.** The linkage keeps the driver joint inside its range. At
5 N·m it stops at 0.789 rad (range 0–0.8; calibrated pad-contact angle
0.776). The open stop overshoots by at most 0.43 mrad. The reported
"aperture saturation" is the two pads pressing on each other past the
calibrated contact angle. That is a physical reading, not a range
violation.

### Interface change (`fbe652f`)

- New `ReadingStatus.OUT_OF_RANGE` (`out_of_range` in observations and
  records). It carries the **raw** value and is not current.
  - Readings beyond the joint range by more than the adapter's
    `POSITION_STOP_TOLERANCE` (Franka 1 mm per finger, Robotiq 5 mrad)
    get this status.
  - Readings within the tolerance keep their status, with the reason "at
    its mechanical stop, X beyond the joint range". Nothing is clipped.
- Franka aperture: the raw sum of the two fingers. It is `out_of_range` if
  either finger is.
- Robotiq: an out-of-range driver angle gives an `invalid` aperture (the
  calibration table does not extend there). At saturation the reason
  states "pads against each other: driver X rad past the calibrated
  contact angle Y rad".
- Evidence derived from an `out_of_range` reading is `invalid`
  (`application/evidence.py`).
- Behaviour change: the session refuses commands while the aperture is not
  current. This now includes out-of-range readings (conservative; kept).

Tests in `test_observation_validity.py` (21) cover:
- invalid and out-of-range positions;
- stale observations;
- timestamps in the future and going backwards;
- missing joints;
- a simulation clock that lags or stands still.

The joint-state readiness timeout is 1.0 s and the future tolerance 0.01 s
(unchanged).

## B. Sensing prototypes

All prototypes are in `grasping_control/experimental/` and
`grasping_simulation/instrumented.py`. None is imported by production
code (`test_production_code_does_not_use_the_experimental_prototypes`),
and every catalogued signal has `enabled_by_default=False`, enforced at
construction.

### Signal catalogue (`experimental/signals.py`)

| Signal | Class | Unit | Hardware availability | Equivalence |
|---|---|---|---|---|
| `joint_position` | stock | m per finger / rad | native: Franka `GripperState.width`, Robotiq `gPO` (0–255) | equivalent in kind; rate, resolution and noise *to verify* |
| `joint_velocity_estimate` | estimated | m/s / rad/s | estimated from position (neither gripper reports velocity; *to verify*) | as good as the position stream |
| `object_detection_status` | estimated | enum | Robotiq `gOBJ`; Franka `is_grasped` after a grasp action | partial: estimated from motion; the vendor logic is not public |
| `actuator_effort` | stock (Robotiq only) | N·m | Robotiq `gCU` motor current (scale *to verify*); Franka: none | **partial**: simulated torque in native units. **Not converted to current** (no actuator model) |
| `fingertip_touch` | instrumented | N | add-on sensor, not stock | assumed sensor; noise, resolution and threshold are assumptions |
| `object_state_and_contacts` | privileged | — | none | evaluator only, never an application input |

**Grasp result versus continuous detection.** The Franka grasp action
returns one success flag:
- the final width must lie within `epsilon_inner` / `epsilon_outer` of the
  width the application states (`franka_grasp_window`);
- it is evaluated once at the end of the action, not continuously.

The Robotiq `gOBJ` is a continuous status (`object_status`: moving;
stopped by contact while opening; stopped by contact while closing; at
the requested position).

Neither is fabricated as a sensor. Both are emulated from motion and
labelled `estimated`.

### Velocity estimation (`experimental/velocity.py`, `d6aa8c1`)

Finite difference, windowed regression and first-order low-pass
estimators. They are evaluated offline on 378 recorded development trials
and empty closures (`benchmarks/adaptive_sensing/velocity.py`,
`results/adaptive_sensing/velocity_estimation.json`) against the
simulator joint velocity. p95 absolute errors during motion, at 100 / 50
/ 25 Hz:

| Gripper, positions | Finite difference | Low-pass 10 ms | Regression 100 ms |
|---|---|---|---|
| Franka, exact | 0.0029 / 0.0066 / 0.025 m/s | 0.011 / 0.011 / 0.025 | 0.054 / 0.053 / 0.042 |
| Robotiq, exact | 0.023 / 0.051 / 0.15 rad/s | 0.061 / 0.072 / 0.16 | 0.56 / 0.57 / 0.46 |
| Robotiq, 256 counts (`gPO`-like) | 0.098 / 0.12 / – rad/s | 0.12 / 0.11 / – | 0.56 / 0.56 / – |

- With exact positions, the plain finite difference is the most accurate
  estimator. Filters add 10–50 ms of contact-detection delay without
  reducing error.
- With 256-count quantisation, the finite difference at 100 Hz still has
  the lowest p95, but its noise at rest rises to 0.048 rad/s.
- At 25 Hz a 30 ms window holds no two samples and gives no estimate
  (reported as such).
- Real encoder noise, latency jitter and the real stream rates are not
  modelled (*to verify*).

### Instrumented gripper (`grasping_simulation/instrumented.py`, `84226c6`)

An experimental gripper configuration with fingertip touch sensors. It is
off by default: `headless_scene(..., instrumented=False)`; the ROS 2
models are unchanged.

- **Implementation.** The model is edited with `mjSpec`:
  - a box site per pad (Franka finger pads; Robotiq `left_pad` and
    `right_pad`) in a non-rendered group;
  - an `mjSENS_TOUCH` sensor per site, measuring the normal force inside
    the site volume.
- **Provenance.** Simulator contact solution. It is an assumed add-on
  sensor, not a model of a specific product.
- **Validated** (`test_instrumented_sensing.py`, 10 tests):
  - physics are identical with and without the sensors;
  - each pad reads within 5 % of its body's contact normal force;
  - the reading is zero when open;
  - the simulated actuator effort is within 1 % of the control output
    (the Robotiq has a velocity bias).
- **Limitations.**
  - `TouchModel` noise, resolution and threshold are assumptions; the
    default is the exact value.
  - The pads also touch each other in empty closures (Robotiq 7.2 N,
    Franka 0.5–0.75 N), so touch alone cannot reject an empty grasp.
  - There is no shear or tactile array, so the sensor measures normal
    force only.

## C. Contact and slip detection

The development trials are recorded once:
- `benchmarks/adaptive_sensing/record.py` gives 378 trials: 360 scenario
  trials and 18 empty, closed-stop and open-stop closures, with the
  instrumented gripper;
- the same commands and phases as `run_trial_v2`;
- **0 classification differences** from the committed headless v2 results
  (`results/experimental_scenarios_v2/headless_v2.jsonl`).

The 8 Robotiq `invalid_evaluation` trials are excluded from scoring.

### Contact detection (`contact.py`, `results/adaptive_sensing/contact_detection.json`)

Truth is the first sample with a gripper-object contact force (evaluator,
offline). A detection before the truth (with a 10 ms slack) is a false
positive; any detection in an empty-gripper run is a false alarm. Every
detector is suppressed at the calibrated closed stop.

| Detector | Franka detected (of 180) | Robotiq (of 172) | False alarms (empty, 9 each) | Latency median / p95, Franka; Robotiq |
|---|---|---|---|---|
| Stall, 50 ms window (gateway tolerances) | 180 | 172 | 0; 0 | 0.06 / 0.26 s; 0.09 / 0.36 s |
| Stall, 100 ms | 180 | 172 | 0; 0 | 0.11 / 0.29 s; 0.13 / 0.40 s |
| Stall, 1 s (the gateway's stall timeout) | 172 (8 missed) | 160 (12 missed) | 0; 0 | 1.00 / 1.10 s; 0.98 / 1.03 s |
| Stall, 50 ms, **no closed-stop gate** | 180 | 172 | 0; **3** | as 50 ms |
| Velocity drop (finite difference, half the reference speed) | 180 | 172 | 0; 0 | 0.00 / 0.01 s; 0.02 / 0.06 s |
| Reference-ramp lag (0.5–2 mm; 0.02–0.1 rad) | 0–120, the rest early | 4–172, the rest early | 4–9; 5–6 | unusable: free-motion lag exceeds the thresholds |
| Robotiq actuator effort at 95 % of the limit, slow, short of target | – | 172 | –; 0 | 0.05 / 0.32 s |
| Touch, either pad > 0.05 N (instrumented) | 180 | 172 | 0; 0 | 0.00 / 0.00 s; 0.02 / 0.05 s |
| Touch, both pads > 0.5 N | 180 | 172 | 0; 0 | 0.02 / 0.26 s; 0.03 / 0.10 s |

How to read these results:

- Stock position gives reliable contact detection on development data
  **if** the closed stop is calibrated and used as a gate. Without the
  gate, the Robotiq closed-stop runs (commanded to 0.8 rad, stopped at
  0.789 rad) look exactly like contact.
- A stall cannot tell a thin object from the stop, a jam or a very soft
  object.
- The gateway's own 1 s stall timeout is too slow for adaptive use.
- Touch latency is close to zero almost by construction: the truth is a
  contact force, and so is the touch reading.
- Untested here:
  - noisy or quantised positions for the detectors (only for velocity
    estimation);
  - deformable objects;
  - real stream latency.

### Slip detection (`slip.py`, `results/adaptive_sensing/slip_detection.json`)

Each trial's load test is classified offline:
- **loss**: contact force zero to the end;
- **slip**: object displacement of 1 mm or more while in contact;
- **stable**: below 0.5 mm;
- **ambiguous**: in between, not scored.

The displacement is relative to the fixed gripper base, so it includes
finger yielding, not only sliding on the pads (pad poses were not
recorded).

| | Franka | Robotiq |
|---|---|---|
| Groups (stable / slip / loss / ambiguous) | 155 / 3 / 12 / 10 | 139 / 8 / 2 / 23 |
| Slips | 1.1–1.5 mm, all `retained` under v2 | 1.0–1.7 mm, 7 `retained`, 1 `excessive_displacement` |
| Finger position change: AUC; slips found; false positives | 0.98; 3/3; **4/155** | 0.91; 8/8; **12/139** |
| Velocity peak | 0.99; 3/3; 4/155 | 0.84; 8/8; 38/139 |
| Robotiq effort change | – | 0.78; 8/8; 48/139 |
| Touch drop (instrumented) | 0.88; 3/3; 43/155 | 0.95; 8/8; 23/139 |
| Loss: position change, velocity, effort | 12/12, no false positive, 0.05–0.13 s after the loss | 2/2, no false positive, 0.11–0.18 s |
| Loss: closed-stop ("object lost") status | 12/12, 0 false positives, 0.055–0.07 s | 2/2, **12 false positives** (every 40 mm sphere trial: pinched at the stop) |
| Loss: touch lost (instrumented) | 12/12, 1 false positive (contact chatter), 0 s | 2/2, 0, 0 s |

Thresholds were chosen on the same trials they are scored on, so these
are optimistic (no held-out data).

**Verdict: slip detection is not reliable with any signal here.**
- The evidence base is thin (11 slips, all about 1–2 mm) and in-sample.
- The indicators respond to any finger yielding under load: they are
  **indirect**.
- Position and velocity rise before the object reaches 1 mm, because the
  fingers move with it. Their false positives are stable grasps that
  yield as much.
- Normal-force touch drops under every load.
- No signal measures object motion relative to the pads.

**Losses are detected:** finger position or velocity show a loss within
0.05–0.18 s.

## D. Retention evidence (`retention.py`, `results/adaptive_sensing/retention_evidence.json`)

Candidate application-visible rules are compared with criterion v2 on the
development trials. The 6 empty and closed-stop closures per gripper are
scored as negatives. They are evaluated after the load test (the last
post-load sample) and before it (the end of the observation window).
Criterion v2 is the reference and is not changed; no rule feeds the
production classifier.

**After the load:**

| Rule (signal class) | Franka: TP / FN / FP / TN (168 retained, 18 not) | Robotiq (157, 21) |
|---|---|---|
| Fingers short of the closed stop (stock) | 168 / 0 / 0 / 18 | 157 / 0 / **1** / 20 |
| Short of the stop and still under load (stock) | 168 / 0 / 0 / 18 | 157 / 0 / 1 / 20 |
| `gOBJ`-like contact status (estimated) | 168 / 0 / 0 / 18 | 157 / 0 / **4** / 17 |
| Franka grasp window, ±5 mm of the stated width (estimated) | 168 / 0 / 0 / 18 | – |
| Touch on both pads > 0.5 N (instrumented) | 168 / 0 / **12** / 6 | 157 / 0 / **21** / 0 |
| Short of the stop and touch (stock and instrumented) | 168 / 0 / 0 / 18 | 157 / 0 / 1 / 20 |

**Before the load:** every rule calls all 14 later losses retained. The
stock rules also call the 13 Robotiq excessive displacements retained.
**Nothing visible before the load predicts how the grasp responds to it.**

Errors and caveats:

- **Robotiq false positive (stock).** A 25 mm cylinder displaced 56 mm by
  the load but still held (`excessive_displacement`). Position cannot see
  how far the object moved in the hand.
- **Robotiq status false positives.** The 3 closed-stop runs read as
  contact, because the stop (0.789 rad) is short of the 0.8 rad command.
  The firmware's own logic might report this differently (*to verify*).
- **Touch false positives.**
  - Robotiq: the pads touch each other in every empty closure.
  - Franka: after a loss the pads interpenetrate past the soft limit.
- **Franka losses.** All 12 are rejected by the stock rule, but the
  position they end at is **out of range**: the application reads
  `out_of_range`, so the observation is invalid, not evidence. On
  hardware the fingers would stop at 0 and the rule would still hold.
  The `object_status` estimate compared absolute distance and reported
  these positions as contact; fixed in `d8b3430`.
- **Correct for the wrong reason.** The 12 Robotiq 40 mm sphere trials
  (`excessive_displacement`, lifted 21 mm during the grasp) end at the
  closed stop. They are rejected because the sphere is pinched at the
  stop, not because the object moved.

## Comparative sensing report

| | Stock (position; Robotiq current) | Estimated (velocity; `gOBJ` / grasp window) | Instrumented (fingertip normal force) |
|---|---|---|---|
| Contact | reliable on development data with a 50 ms stall and a calibrated closed-stop gate; 0.06–0.09 s median | velocity drop: reliable, 0–0.02 s median | reliable, ~0 s; cannot reject the pads touching each other |
| Slip | not reliable (indirect; 4 / 12 false positives in sample) | not reliable | not reliable (normal force only; 23–43 false positives) |
| Loss | reliable, 0.05–0.18 s | reliable; Robotiq stop status has 12 false positives (small objects at the stop) | reliable, ~0 s |
| Retention (after load) | 363 / 364 agree with v2 | `gOBJ`-like 360 / 364; Franka grasp window 186 / 186 | alone 331 / 364; useful only with position |
| Prediction before load | none | none | none |
| Hardware status | equivalent in kind; rate, resolution and noise *to verify* | derived from stock | add-on sensor; parameters assumed |

**Recommended minimum viable sensing configuration** for the next phase
(simulation; to be confirmed on hardware):

1. **Stock joint position** for both grippers, timestamped, with the
   `out_of_range` validity check. Include a calibrated closed-stop
   position per gripper (Franka 0 m per finger; Robotiq 0.776 rad pad
   contact, with the mechanical stop at 0.789 rad).
2. **Estimated velocity** by plain finite difference at 50–100 Hz,
   unfiltered.
3. **Contact** from a 50 ms stall or a velocity drop, gated at the closed
   stop. Not the gateway's 1 s stall timeout.
4. **Retention evidence** from "short of the closed stop after the load
   test, observation valid". Report it as evidence, not as v2 success.
5. **Robotiq motor current** only once a current model is calibrated
   (otherwise it is privileged torque mislabelled as current).

No additional sensor is needed for contact, loss and post-load retention
on this data.

**Slip, and any prediction of a load's effect, are not observable with
this configuration.** The minimum addition that could change that is a
sensor of relative motion or shear at the pads, for example a tactile
array or a slip sensor. A normal-force pad does not suffice (above). A
wrist force/torque sensor would show load changes but not where the
object slides. This needs architecture approval and hardware data.

**Remaining uncertainty.**
- The hardware stream rates, quantisation and noise.
- Whether real `gOBJ` and `is_grasped` behave like the emulations.
- Soft and deformable objects.
- Larger slips: none of the development scenarios produces slips between
  2 mm and loss.

## E. Adaptive command execution

### Mechanisms

- **New gateway goal** (supported path): the same target with a new speed
  or effort.
  - The gateway preempts the active goal. The first goal ends `aborted`,
    outcome `preempted`, so arbitration is preserved.
  - It sets the new PID output clamp (the effort limit).
  - It sends a new trajectory. joint_trajectory_controller (closed loop)
    **starts it from the measured position**.
- **Clamp adjustment** (experimental, `grasping_simulation.experimental_adjust`,
  `63f420e`): sets only the PID output clamp parameters, leaving the
  active trajectory and the PI integral untouched.
  - It is bounded: values outside the configured effort range, or beyond
    an optional step limit, are refused, never clipped.
  - It **bypasses the gateway's arbitration** (the gateway does not know
    the limit changed; its next goal sets its own).
  - Unit tests: `test_experimental_adjust.py`.

### Measurements (`benchmarks/adaptive_command/adjust.py`, `results/adaptive_command/adjust.jsonl`)

Setup:
- through ROS 2, development object `cylinder_d30`, the frozen grasp
  command, 3 repetitions per case and gripper;
- forces in actuator units, read from the evaluator's actuator states;
- "held" means the grasp completed and the support removed: the object is
  held against gravity alone (see the blocker below).

| Case | Franka (20 N grasp) | Robotiq (2.5 N·m grasp) |
|---|---|---|
| Held, new goal, effort halved | force to the new limit in 0.02–0.08 s; fingers relax 0.18–0.21 mm (elastic); object < 0.1 mm | new limit in 0.05–0.07 s; relax 3.5 mrad; object < 0.1 mm |
| Held, clamp, effort halved | the same (0.02–0.04 s) | the same (0.05 s) |
| Held, new goal, effort doubled | **force first falls to 13.4–13.8 N** (below the 20 N holding it), then 40 N after 0.52–0.53 s | **falls to 2.25 N·m**, then 5 N·m after 0.07–0.13 s |
| Held, clamp, effort doubled | **no dip** (stays at 20 N), 40 N after 0.44–0.45 s (PI build-up) | no dip, 5 N·m after 0.04–0.06 s |
| First contact, new goal, effort doubled | first goal aborted (preempted); fingers **open 0.40–0.52 mm**; 40 N after 0.81–0.83 s | first goal aborted; ≤ 0.09 mrad opening; 5 N·m after 0.07–0.09 s |
| Free motion, new goal, speed halved | new speed within 0.06–0.12 s; no backtracking | within 0.03–0.09 s; ≤ 0.11 mrad backtracking |

Every request was answered within 1.4–76 ms of wall time. No force
exceeded the higher of the two limits: when the limit was raised, the
largest force was 0.05 % above the new limit; when lowered, the force fell
from the old limit (at most 0.02 % above it).

The dips and the contact opening come from the reference restart. The new
trajectory starts at the measured position, so the proportional part of
the squeeze is lost until the reference has moved away from the contact
again. The integral holds only what it had built.

**Blocker found.** The evaluator's load, from mujoco_ros2_control 0.1.4's
`ExternalWrenchPlugin`, sleeps in its service callback for the whole
wrench duration. That blocks the simulation node's executor, which also
serves the PID parameters. While an external load acts:
- a gateway goal ends `execution_failed` after 2 s ("effort limit not
  applied: /mujoco_ros2_control_node/set_parameters did not answer");
- the clamp adjustment gets no answer.

This was observed in the first run. It is an evaluator-tool artefact, not
a property of the gripper, but it means adjustment under an external load
cannot be measured through ROS 2 until the load is applied differently.

### Verdict

| Mechanism | Status |
|---|---|
| Lowering the effort limit mid-grasp | works with either mechanism on development data; **not advertised as supported** |
| Raising the effort limit mid-grasp by a new goal | works, but **transiently lowers the force** below the held value. Not suitable as an adaptive "tighten" without a reference that does not restart |
| Raising it by clamp adjustment | no dip; but bypasses arbitration. A supported form would be a gateway operation "adjust the active goal's effort limit" (same parameters, no new trajectory, bounded, refused without an active goal). **Proposal only, needs approval** |
| Speed change mid-ramp | works by a new goal; no backtracking in free motion. No other mechanism in the installed controllers was found (*to verify*: newer joint_trajectory_controller speed scaling) |
| Hold, stop, latch | **not supported** (03D verdict unchanged) |

### Measured-position latch and a C++ plugin

- Cancelling a joint_trajectory_controller goal already holds the
  **measured** position. So a measured-position latch exists, at
  action-layer latency, but it drops the proportional squeeze (03C:
  52–131 % of the force remained).
- The 03D stop switch latches the **reference**, not the measured
  position.
- A latch that preserves the grip force needs the PID state or the
  effort, and the PID runs inside the simulated hardware interface:
  - a controller cannot read its integral;
  - the joints export only a position command interface ("position
    control enabled (velocity, effort disabled)").

Conclusions:
- Bounded effort and speed adjustment **do not need** a C++ plugin.
- A realtime, force-preserving hold or stop **does**: a C++ ros2_control
  controller that, in its update, latches the measured position and
  manages the effort. It also needs the hardware to export an effort
  command interface, with the position loop moved into that controller.
  That changes the frozen actuation path and needs architecture approval.
  It was not done.

## F. CI reliability

### The Robotiq servo failures in 03D (run 48334270959)

- **`test_grasp_cycle[robotiq_2f85, servo]` "4 != 5": a gateway race
  (execution behaviour).** It is fixed in `2d4a8c7`.
  - In the log, the gateway accepted the cancellation, but the controller
    **never logged a cancel request**; the goal succeeded after its stall
    timeout. (The servo stops at 0.789 rad, outside the 0.01 rad goal
    tolerance of 0.8.)
  - rclpy calls the cancel callback **before** it marks the goal as
    cancelling. The gateway's callback looked up the forwarded goal
    (none yet), while the execute thread registered it and read
    `is_cancel_requested` (not yet set). Neither side forwarded the
    cancellation.
  - The callback and the registration now exchange the request under a
    lock (`test_gateway_cancel.py` covers both orders).
  - Separately, the test now asserts that its cancellation was accepted
    before it checks the status (`103f2e5`). A cancellation that arrives
    after the goal ended (a stalled host) now fails with that cause
    instead of "4 != 5". The assertions are not weakened.
- **`test_cancellation[robotiq_2f85, servo]` "6 != 5": runner
  scheduling.** Not changed.
  - The controller manager did not answer for 2.87 s ("no recent answer
    from controller_manager"). The forwarded goal was not accepted within
    the acceptance timeout, and the gateway ended the goal `timeout`
    (status aborted).
  - Outcome accounting was correct: the controller never confirmed
    anything. No retry, skip or larger tolerance was added.

### Other 03D failures, classified

| Run | Failure | Cause |
|---|---|---|
| 48304835289, 48319358967 | `test_cancellation_recovery_ros`: cancellation not confirmed; 1.32 s not less than 1.0 | wall-clock bounds on a loaded runner |
| 48314894302 | `test_gateway_ros` and others: 1.48 s not less than 1.0; 3.414 not greater than 3.416 | wall-clock bounds on a loaded runner |
| 48317164869 | `test_unconfirmed_cancel_ros`: 5.21 s not less than 5.0 | wall-clock bound on a loaded runner |
| 48315231596, 48374759798 (merge PR) | setup: `libheif` 404 from the Ubuntu security mirror | infrastructure (apt mirror), before any test |

### Constrained resources

Locally (4 CPUs, with 4 busy processes competing), after the fix:
- `test_grasp_cycle_ros` passed 3 of 3;
- `test_adapter_integration_ros` passed 3 of 3;
- all 9 cancellations reached the controller.

The stalls seen on GitHub runners (2–3 s) were not reproduced locally, so
this is not proof that CI is now repeatable. Options for a decision:
- larger runners;
- running the simulation-heavy launch tests in a separate job;
- a test-side host-stall detector that reports a stall as such.

None was applied.

## G. Validation

- Local, full `colcon test` of grasping_simulation and grasping_control
  at `bedb046`: 69 CTest targets, **1806 tests, 0 errors, 0 failures,
  7 skipped**.
- Under CPU load (4 busy processes on 4 CPUs): `test_grasp_cycle_ros` and
  `test_adapter_integration_ros` passed 3 of 3 each after the gateway fix.
- GitHub CI on this branch, at the time of writing:
  - passed: `fbe652f`, `b5d723e`, `8456e71`, `d6aa8c1`, `1d01aba`;
  - failed: `84226c6`, `b42f93a`, `d8b3430`. Every failure is a
    wall-clock bound in a launch test (for example 1.26 s, 2.01 s and
    2.98 s not less than 1.0 s; a readiness check not raised in time) or
    an outcome after a stalled controller. These are the same classes as
    in 03D (section F). The failing tests vary from run to run, and none
    is in the code changed by those commits;
  - later commits were still queued or running.
  - A gateway "process has died" in one run is an `RCLError` from a
    second `rcl_shutdown` at teardown, after the test ended. It is
    pre-existing and not an assertion failure.
- Frozen conventional baseline: `tune.py --split development` and
  `--split held_out` with `--require-clean`, then `compare.py`: **all four
  files reproduced**.
- Development recording: 0 classification differences from the committed
  headless v2 results.
- Lint and type checks: ruff, flake8 and strict mypy clean.
- `8456e71` registers the 03D `test_gateway_status` (added in `884085e`
  but never registered with CTest), and the new pytest files.

## Proposed production interface changes (not made)

1. A `velocity` field in `GripperObservation`, estimated by finite
   difference, labelled `estimated` with its sample spacing.
2. A contact event with its detector (stall 50 ms or velocity drop) and
   its validity, replacing the use of the gateway's 1 s `stalled` for
   adaptive decisions.
3. A calibrated closed-stop position per gripper in the capability
   profile, used as the contact gate and for retention evidence.
4. A gateway operation to adjust the active goal's effort limit without
   restarting its trajectory (section E).
5. Retention evidence as a separate, labelled field next to (not inside)
   the outcome classification.

Each needs architecture approval. None was implemented in production
code.

## Reproduction

```bash
source .venv/bin/activate && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
# A. stops
python benchmarks/observation_validity/stops.py --output results/observation_validity
# B-D. record development trials once (cached), then the analyses
python benchmarks/adaptive_sensing/record.py --cache /tmp/series.json.gz
python benchmarks/adaptive_sensing/velocity.py --cache /tmp/series.json.gz --output results/adaptive_sensing
python benchmarks/adaptive_sensing/contact.py --cache /tmp/series.json.gz --output results/adaptive_sensing
python benchmarks/adaptive_sensing/slip.py --cache /tmp/series.json.gz --output results/adaptive_sensing
python benchmarks/adaptive_sensing/retention.py --cache /tmp/series.json.gz --output results/adaptive_sensing
# E. adjustment through ROS 2 (own domain)
ROS_DOMAIN_ID=86 python benchmarks/adaptive_command/adjust.py --output results/adaptive_command
# G. tests and the frozen baseline
cd ros2_ws && colcon test --packages-select grasping_simulation grasping_control && colcon test-result --verbose && cd ..
python benchmarks/conventional_baseline_tuning/tune.py --split development --require-clean --output /tmp/baseline
python benchmarks/conventional_baseline_tuning/tune.py --split held_out --require-clean --output /tmp/baseline
python benchmarks/conventional_baseline_tuning/compare.py /tmp/baseline
```

## Outstanding blockers

1. **Hardware equivalence is unverified.** Stream rates, `gPO`
   resolution, `gCU` scale, the `gOBJ` and `is_grasped` logic, and
   encoder noise all need datasheets or hardware.
2. **Slip is unobservable** with stock, estimated or normal-force signals.
   A shear or relative-motion sensor needs a decision. The development
   scenarios produce no slips between 2 mm and loss.
3. **The evaluator load blocks the simulation node.** Effort changes and
   gateway goals fail during an external load. Fixing it means patching
   or replacing mujoco_ros2_control 0.1.4's `ExternalWrenchPlugin`, or
   applying loads another way; a dependency decision.
4. **A force-preserving hold or stop needs a C++ ros2_control controller
   and an effort command interface.** Architecture approval.
5. **The Franka finger limit is soft in the model** (13.7 mm past the
   closed stop at 20 N; 8–10 mm after every loss). It is flagged by
   `out_of_range`, not fixed: changing the model would change the frozen
   results.
6. **CI runners stall for seconds.** Cause identified; no
   infrastructure change made.

## Decisions required before adaptive control

1. The approved signal set: stock position plus estimated velocity
   (recommended), and whether Robotiq current is modelled.
2. Whether slip handling is in scope without a new sensor (recommended:
   no; treat slip as unobservable).
3. The contact-detection definition and its parameters (window, gate,
   calibrated stops) for production.
4. Whether effort adjustment becomes a gateway operation (no reference
   restart), and its bounds (range, step, only during an active goal).
5. Whether to build the C++ controller for hold, stop and latch, and to
   change the actuation interface accordingly.
6. How evaluator loads are applied in ROS 2 (blocker 3).
7. How retention evidence is reported beside criterion v2, and whether the
   Franka soft limit is corrected in the model (which needs new frozen
   results).

## Commits

| Commit | Task |
|---|---|
| `fbe652f` | A1–A3: out-of-range readings, Franka aperture, Robotiq saturation reason, tests |
| `b5d723e` | A2: stop measurements |
| `84226c6` | B8: instrumented gripper (touch sensors, effort read-out) |
| `b42f93a` | B4–B7: experimental sensing interface, velocity estimators, detectors |
| `8456e71` | test registration, including the 03D omission (additional) |
| `d6aa8c1` | B5: development recording and velocity evaluation |
| `1d01aba` | C9–C10, C12: contact-detection benchmark |
| `f48b4ef` | C11–C12: slip and loss analysis |
| `d8b3430` | fix in the B6 status estimate, found by D (additional) |
| `a7e082b` | D13–D14: retention evidence |
| `63f420e` | E17: experimental effort adjustment |
| `5c0ee81` | E16–E18: adjustment measurements |
| `2d4a8c7` | F19: gateway cancellation race |
| `103f2e5` | F19: test diagnostic (additional) |
| `bedb046` | G22 and D15: results and the comparative sensing report (combined) |
| this commit | G21: validation results (additional: the test run finished after `bedb046`) |

The comparative sensing report (D15) is combined into this page. No
separate commit was made for E18 (analysis only, in this page).

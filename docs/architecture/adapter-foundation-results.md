# Gripper adapter foundation: results

Engineering assignment 03A ("Engineering closure and gripper adapter
foundations"), tasks 05–19, branch
`engineering/gripper-adapter-foundation`. This page records what was built,
what was measured and what is still to be decided. It is a results record,
**not** an architecture specification: the components below are internal
and replaceable, and are not the common gripper interface. All numbers come
from the simulation. **None is a claim about the real Franka hand or
Robotiq 2F-85.**

## Branch dependency

This branch is based on `engineering/gripper-control-hardening` at its
task 04 (`8e5afbc`, `docs: record engineering closure validation`). Tasks 01–04 of
the same assignment are on that branch only and await approval for `main`.
This branch must be merged after it (or with it); merged alone it would
bring the hardening commits along.

## Scope

Built: a capability representation and per-gripper profiles, their
discovery and validation, unit conversions, a Franka hand adapter, a
Robotiq 2F-85 adapter with an offline aperture calibration, capability-aware
command limits, a client of the gripper command gateway, and their tests.

Not built, as required by the assignment: a final common interface, custom
messages or actions, outcome classification, controllers or policies,
memory or transfer, automatic release or hold, and new mechanical designs.
Nothing here changes the gateway, the controllers or the simulation models.

## Components

All in `ros2_ws/src/grasping_control/grasping_control/` (application side
of the observation boundary; the static boundary tests scan the
`adapters` subpackage too).

| Module | Contents |
|---|---|
| `capabilities` | `Command` (native, translated, none) and `Observation` (observable, estimated, unavailable, evaluator-only) per `Quantity`; `GripperCapabilities` for one gripper and backend; `CapabilityCatalog`; `load_capabilities` / `parse_capabilities`, validated against `config/grippers.yaml` |
| `config/capabilities.yaml` | the profiles of `franka_hand` and `robotiq_2f85` |
| `units` | `convert` between units of one dimension (refuses others: N is never converted to N·m, A never to N·m); aperture ↔ finger position and speed; `PiecewiseLinear` monotonic mappings without extrapolation |
| `adapters/common` | `GripperAdapter` (profile binding, `limits`, `checked`, `observe`), `NativeCommand`, `JointSample`, `Reading` / `ReadingStatus`, `GripperObservation`, `AdapterError`, `CommandRejectedError` |
| `adapters/franka` | `FrankaHandAdapter`: total aperture ↔ `finger_joint1` |
| `adapters/robotiq` | `RobotiqAdapter`, `ApertureCalibration`: pad opening ↔ `left_driver_joint` angle |
| `adapters/gateway_client` | `GatewayClient`: sends a `NativeCommand` to `/gripper/command`; `goal_for` builds the goal |
| `config/robotiq_2f85_aperture.yaml` | the generated calibration table |

`grasping_simulation/aperture_calibration.py` generates the calibration
offline from the MuJoCo model. It reads simulator geometry and is therefore
listed among the ground-truth modules that application code may not
import.

## Capability profiles

The gateway's native interface is unchanged: one joint, position, and
for the `trajectory` backend (`force_pid`) a speed and an effort limit.
`parallel_gripper` (`servo`) accepts the position only.

| Quantity | Franka hand | Robotiq 2F-85 |
|---|---|---|
| position (native) | `finger_joint1`, m; command native; **observable** (`/joint_states`) | `left_driver_joint`, rad, 0 open; command native; **observable** |
| speed (native) | m/s per finger; command native (`trajectory` only); evaluator-only | rad/s of the driver; command native (`trajectory` only); evaluator-only |
| effort (native) | N, actuator (tendon) force limit; command native (`trajectory` only); evaluator-only | N·m, actuator torque limit on the driver tendon; command native (`trajectory` only); evaluator-only |
| aperture | m, sum of both fingers; translated to position; **observable** | m, between the pads; translated with the calibration; **estimated** |
| aperture_speed | m/s, twice the finger rate; translated to speed; evaluator-only | not commandable (the mapping is not linear); unavailable |
| grasp_force | N; not commandable; evaluator-only (contacts) | same |
| motor_current | A; not commandable; **unavailable** (not modelled) | same; the simulation has a torque, not a current |
| object_detected | not commandable; **unavailable**; never inferred from ground truth | same (the real gripper's object status is not modelled) |
| object_pose | not commandable; evaluator-only | same |

Profile validation (`test_capabilities`, `test_capability_profiles`,
`test_capability_discovery`):

- a quantity's unit must match its dimension; a command range exists only
  for a native quantity and comes from `grippers.yaml`; a source is given
  only for an observable or estimated quantity;
- a native command must be supported by the backend's limits in
  `grippers.yaml`, and the joint must match it;
- unknown grippers, backends, quantities, units and fields are rejected with
  `CapabilityError` (`UnknownProfileError` for a missing profile);
- no profile names an evaluator topic (checked by the boundary tests).

## Commands

| Adapter call | Native command | Conversion |
|---|---|---|
| `FrankaHandAdapter.command(aperture, aperture_speed, actuator_effort)` | `finger_joint1` = aperture / 2, speed = aperture_speed / 2, effort unchanged (N) | linear, exact |
| `FrankaHandAdapter.native(position, speed, effort)` | as given | none |
| `RobotiqAdapter.command(aperture, driver_speed, actuator_torque)` | driver angle from the calibration; speed in rad/s and torque in N·m unchanged | calibrated, see below |
| `RobotiqAdapter.native(driver_position, driver_speed, actuator_torque)` | as given | none |

Every command is checked before it is returned (`GripperAdapter.checked`,
which reuses `GripperLimits.validate` from the gateway). A command outside
the gripper's limits, or with a speed or effort the backend does not
support, raises `CommandRejectedError` with the gateway's error codes. A
Robotiq opening outside the calibrated range is rejected the same way, on
field `aperture`. Non-finite values raise `UnitError`. Nothing is clipped.
The adapter's check is a convenience: the gateway validates again and stays
the authority.

## Observations

`observe(sample, now)` turns the latest `/joint_states` sample into a
`GripperObservation` with one `Reading` per quantity of the profile. Each
reading has a status:

| Status | Meaning | Value |
|---|---|---|
| `measured` | from a current joint state | yes |
| `estimated` | computed from a current measurement with a model | yes |
| `stale` | the sample is older than 1.0 s (the gateway's joint-state timeout) | the last value, marked |
| `missing` | no sample, or the joint is not in it | none |
| `invalid` | NaN or infinite, a sample from the future, or outside the model's domain | none |
| `unavailable` | the profile does not provide the quantity to applications (unavailable or evaluator-only) | none |

A missing, NaN or zero-filled field is never reported as a measurement:
`/joint_states` velocity and effort are NaN in this simulation, and speed,
effort, grasp force, motor current and object detection are always
`unavailable` with a reason, even when the message carries a number.
Torque is never reported as current, and no object status is derived.

## Robotiq aperture mapping

The calibration maps the driver angle to the distance between the pad
contact surfaces, measured headless with the `servo` model in free motion:
targets every 0.02 rad, 1.0 s each, 41 points. The first point is
extrapolated linearly to 0 rad, and the last one is where the pads touch
(opening 0, at 0.776 rad). Open, the pads are 85.4 mm apart.
`ApertureCalibration` requires the opening to decrease strictly, to span
0 rad to 0 m, and to be in rad and m; it does not extrapolate (an angle
beyond the touch point is reported as opening 0, "pads against each
other"; a negative angle is invalid).

| Check | Result |
|---|---|
| table vs. the model in free motion (`test_the_table_matches_the_model`) | within 0.1 mm at the calibration points; interpolation error below 0.01 mm |
| forward and inverse agree | 1e-9 rad |
| commanded opening → reached pad gap, headless (`test_adapter_roundtrip`) | within 0.3 mm |
| reached gap → estimate from the measured angle | within 0.1 mm |
| ROS 2, through the gateway (`test_adapter_integration_ros`) | within 4 mm of the command (servo steady-state offset included) |

**In contact the estimate is not exact.** The adaptive fingers tilt when
they meet an object, so the pad gap at a given driver angle differs from
free motion. Estimate minus object width, measured at the final grasp
(`test_contact_estimates_are_bounded_but_not_exact`):

| Object | Error (mm) |
|---|---|
| cube_40 | −1.36 |
| cylinder_d30 | −1.73 |
| cylinder_d50 | +0.37 |
| cylinder_d70 | +1.06 |

The test requires the error to be below 2.5 mm and, to keep the limitation
visible, above 0.5 mm for at least one object. The reading's reason says
so: "free-motion calibration; not exact while the fingers touch an
object". The calibration is generated offline and loaded from a file; no
simulator geometry is read at run time.

Limits of the mapping:

- simulation only; the real gripper's opening-to-position relation is not
  modelled;
- it depends on the vendored MJCF and MuJoCo 3.12.0 (recorded in the file);
  a model change needs a new calibration;
- it uses the left driver only (the drivers are coupled within 1e-5 rad in
  free motion);
- opening speed cannot be commanded or estimated.

## Gateway integration

`GatewayClient` sends a `NativeCommand` as a `ParallelGripperCommand` goal
on `/gripper/command` and returns the goal future; it reuses the gateway's
validation, deadlines and cancellation unchanged.
`test_adapter_integration_ros` runs a separate application node with only
the adapter, the client and `/joint_states`, for `franka_hand` (`force_pid`)
and `robotiq_2f85` (`servo`):

| Test | Checks |
|---|---|
| `test_an_aperture_is_executed_and_observed` | two apertures reach the gateway, succeed and are observed within 4 mm |
| `test_rejected_commands_cause_no_motion` | an out-of-range aperture is refused by the adapter; an out-of-range native command sent directly is rejected by the gateway; the aperture does not change (1 mm) |
| `test_cancellation` | a cancelled goal ends as `canceled` |
| `test_execution_deadline` | with `execution_timeout` 0.05 s the goal ends as `timeout` (aborted) |
| `test_the_application_uses_no_evaluator_data` | the application node subscribes to `/joint_states` (and `/clock`, `/parameter_events`) only, and is a client of `/gripper/command` only |

## Test results

| Area | Tests |
|---|---|
| Capabilities | `test_capabilities` (17), `test_capability_profiles` (8), `test_capability_discovery` (32) |
| Units | `test_units` (30) |
| Franka adapter | `test_franka_adapter` (25) |
| Robotiq adapter | `test_robotiq_adapter` (10), `test_robotiq_calibration` (11, headless MuJoCo) |
| Command limits | `test_adapter_command_limits` (17) |
| Unsupported and missing capabilities | `test_unsupported_capabilities` (29, over the four gripper and backend pairs) |
| Round trip | `test_adapter_roundtrip` (9, headless MuJoCo) |
| ROS 2 integration | `test_adapter_integration_ros` (5 tests × 2 configurations) |

188 adapter and capability tests (above) and the ROS 2 integration test
were added. On the development container, after the rebase onto `8e5afbc`:
the `grasping_control` tests without ROS 2 passed (321, including the
existing ones). Before the rebase (the rebase changed documentation only),
colcon for `grasping_control` passed, `test_adapter_integration_ros` and
its lint checks included: 307 tests, 0 errors, 0 failures, 0 skipped. The
complete `scripts/check.sh --ros` run on this branch had not finished when
this page was written; its result is reported with the assignment, not
here.

## CI results

The first CI run of this branch (commits 05–18, pushed together, so CI
ran for `a897245` only) had not finished when this page was written. The
results are on the branch's Actions page and in the assignment report. The
hardening branch's CI is recorded in
[control-hardening-results.md](../simulation/control-hardening-results.md#engineering-closure-assignment-03a).

## Commits

| Task | Commit | SHA |
|---|---|---|
| 05 | feat(capabilities): establish gripper capability representation | `c7451da` |
| 06 | feat(capabilities): define simulated gripper profiles | `090c959` |
| 07 | feat(capabilities): implement capability discovery | `0177a9a` |
| 14 | feat(core): establish gripper unit conversion utilities | `7cc1864` |
| 08 | feat(franka): establish adapter foundation | `90fd28c` |
| 09 | feat(franka): implement native command translation | `f504799` |
| 10 | feat(franka): implement observation handling | `2c1620d` |
| 11 | feat(robotiq): establish adapter foundation | `fb0eb42` |
| 12 | feat(robotiq): implement calibrated aperture mapping | `34cd356` |
| 13 | feat(robotiq): implement command and observation translation | `f6bbc7e` |
| 15 | feat(control): enforce capability-aware command limits | `e17756e` |
| 16 | test(capabilities): validate unsupported and missing capabilities | `1a84e81` |
| 17 | test(adapters): validate gripper adapter foundations | `0b8ddec` |
| 18 | test(adapters): validate multi-gripper ROS2 integration | `a897245` |
| 19 | docs: record gripper adapter foundation results | this commit |

**Reordered:** task 14 (unit conversions) was done before task 08, because
the Franka and Robotiq translations (09, 12) use it. No task was skipped or
combined, and there is no additional commit.

## Remaining decisions

1. **The common gripper interface**: which quantities the application
   commands (aperture, native or both), in which units, and whether it is a
   custom action. The adapters' `command`/`native` methods are placeholders
   for that decision.
2. **Robotiq opening during contact**: accept the free-motion estimate
   (error up to about 2 mm here), or model the adaptive fingers.
3. **Opening speed for the Robotiq**: a driver rate limit is not an opening
   rate limit. Either keep the driver speed, or vary the limit along the
   stroke.
4. **Joint velocity and effort in `/joint_states`** are NaN. Publishing
   measured values would make speed and effort observable; until then they
   stay unavailable.
5. **Stale threshold**: 1.0 s, the gateway's joint-state timeout. A policy
   may need a tighter one.
6. **Object status and motor current** are not modelled. Whether to model
   them (for example from the Robotiq's object detection) is open; they are
   never inferred.
7. **Where the adapters run**: in the application process (as here) or
   behind the gateway.

## Reproduction commands

Environment and full checks: see
[control-hardening-results.md](../simulation/control-hardening-results.md#reproduction-commands).

```bash
scripts/check.sh --ros
```

Adapter tests only, without ROS 2 (from `ros2_ws/src/grasping_control`):

```bash
PYTHONPATH=$PWD:$PWD/../grasping_simulation:$PYTHONPATH python -m pytest -q test/test_capabilities.py test/test_capability_profiles.py test/test_capability_discovery.py test/test_units.py test/test_franka_adapter.py test/test_robotiq_adapter.py test/test_robotiq_calibration.py test/test_adapter_command_limits.py test/test_unsupported_capabilities.py test/test_adapter_roundtrip.py
```

ROS 2 integration (with the workspace built and sourced):

```bash
cd ros2_ws && colcon test --packages-select grasping_control --ctest-args -R test_adapter_integration_ros && colcon test-result --verbose
```

Regenerate the Robotiq calibration after a model change (from the
repository root, with the workspace sourced):

```bash
python3 -m grasping_simulation.aperture_calibration --output ros2_ws/src/grasping_control/config/robotiq_2f85_aperture.yaml
```

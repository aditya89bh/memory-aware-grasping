# Simulated Robotiq 2F-85

Status of the simulated Robotiq 2F-85 used by the simulation foundation.
Every statement below is backed by a test named in the section; capabilities
that were not verified are listed as such.

## Model

- Source: MuJoCo Menagerie `robotiq_2f85/2f85.xml` at
  `526cc497b73413ecd990200b926be9357c6e6b26`, vendored unmodified with its
  BSD-2-Clause licence (Copyright (c) 2013, ROS-Industrial)
  (`mjcf/third_party/menagerie/robotiq_2f85/`, checksums in `PROVENANCE.md`).
- Scene: `mjcf/robotiq_2f85/scene.xml` mounts the gripper, fingers down,
  0.3 m above the floor of the shared world (fingertip `pinch` site at
  0.144 m). The gripper is fixed; no arm is simulated.

## Model mechanics (unmodified model)

Measured with the MuJoCo 3.12.0 Python bindings, timestep 0.002 s
(`test/test_robotiq_model.py`):

| Property | Value |
|---|---|
| Linkage | per side: `driver` (actuated through the tendon), `coupler`, `spring_link`, `follower` joints; four-bar loops closed by `connect` equality constraints |
| Coupling | the two driver joints are coupled by a joint equality constraint (difference < 1e-5 rad); followers are **not** coupled across sides |
| Actuator | `fingers_actuator`: position servo on tendon `split` (mean driver angle), ctrl 0 … 255 mapped to 0 … 0.8 rad; kp 100, kv 10; forcerange ±5 |
| Steady-state offset | driver settles 0.002–0.003 rad above the target: the spring links load the servo |
| Free motion | followers counter-rotate (|follower + driver| < 0.03 rad), keeping the pads parallel; pad-centre distance 0.093 m open, decreasing monotonically while closing |
| Full close (ctrl 255) | pads meet at driver ≈ 0.781 rad (not 0.8) |
| Timing | closing to 95 % of the final driver angle in 0.268 s; opening to 1 % of the range in 0.516 s |
| Force | the tendon force saturates at the ±5 forcerange during motion |
| Adaptive behaviour | with a fixed 15 mm cylinder between the proximal links, the drivers close to 0.796 rad while the distal links leave the parallel configuration (|follower + driver| > 0.3 rad on at least one side) and settle differently on each side |
| Stability | six alternating 1 s open/close cycles without divergence |

### Consequences for grasping experiments

- The simulated fingers conform to objects (underactuated linkage), as the
  real 2F-85 does; whether contact forces match the real gripper was not
  validated.
- The actuator has no speed or force input other than its fixed gains and
  force limit. The real gripper's speed and force settings (and the
  object-detection status that depends on them) have no simulated counterpart
  in the model itself.

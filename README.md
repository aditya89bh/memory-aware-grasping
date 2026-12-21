# memory-aware-grasping

A ROS 2 framework that tests one question in simulation: **can a record of
past grasps make an existing parallel gripper grasp more reliably, using
software alone?**

Two real gripper models, the Franka Hand and the Robotiq 2F-85, run in
MuJoCo behind `ros2_control`. Three grasp controllers run on them:

- a conventional controller;
- a bounded, rule-based adaptive controller;
- a memory-aware controller that sets the adaptive controller's parameters
  from an experience database.

Every claim in this repository comes with the experiment that produced it,
negative results included.

> **Status: simulation only.** Nothing here is a measurement on real
> hardware or a claim about the real grippers. Grasp outcomes are judged
> after each trial by an offline MuJoCo evaluator. A running controller
> never sees the evaluator's judgement or any other simulator ground truth.

## Main findings

The detail is in the linked reports. All results are from simulation.

1. **The adaptive controller helps the Franka Hand, not the Robotiq.**
   Franka retained the object in 120/120 development trials (E1), against
   112/120 for the conventional controller. On unseen validation objects
   (E2) it retained 95/96 against 90/96. On the Robotiq the adaptive
   controller was no better than the conventional one: 104 against 107 of
   120 in E1, and 76 against 77 of 96 in E2.
   ([06A report](docs/architecture/comparative-evaluation-06A.md))
2. **Memory-selected initial effort had no measurable effect.** Across 432
   E1 and E2 pairs, memory changed the initial parameters in only 19
   (4.4 %). Its retention was within ±1.7 % of the adaptive controller's
   in every condition, and every confidence interval included zero. 17 of
   the 19 changes traced back to flaws in the history, not to real
   evidence. ([06A](docs/architecture/comparative-evaluation-06A.md),
   [06B](docs/architecture/memory-decision-authority-results.md))
3. **Memory-selected holding effort: a promising but unproven result on
   Franka, and nothing on Robotiq.** In a 60-pair development evaluation
   (D06C):
   - On Franka, memory matched the adaptive controller's 60/60 retention
     with a lower mean holding effort (23.5 N against 30 N).
   - Memory also avoided the 4 losses of a plain reduced-hold baseline
     (20 N, 56/60).
   - This is **in-sample**: memory had seen these contexts. The 4-pair
     difference is not statistically significant (p = 0.125). Memory also
     kept 30 N in 17 trials that did not need it.
   - On the Robotiq, memory added nothing over simply lowering the default
     holding effort.
   ([section 11](docs/architecture/memory-decision-authority-results.md#11-step-3-memory-decided-holding-effort-d06c))

**Overall:** memory did not improve grasp reliability over a well-tuned
adaptive controller in any out-of-sample test run here. The one positive
signal, a lower Franka holding effort, still needs a held-out check.

## Limitations

- **Simulation only.** No real hardware was used, and no sim-to-real
  transfer was attempted.
- **No retention sensor.** The grippers' own joint readings cannot confirm
  that an object is still held. A controller's own outcome is therefore
  `unknown`.
- **Labels come from the simulator.** The experience histories are
  labelled offline by the MuJoCo evaluator ("simulation-supervised").
  These labels are kept out of every running controller. A real system
  would need another source of outcome labels.
- **Small samples.** There are 60–120 paired trials per condition. Running
  the same configuration twice gives a different outcome in 1–3 % of
  pairs, so smaller effects cannot be detected.
- **Narrow scope.** The study covers two grippers, parallel-jaw grasps of
  simple shapes and fixed load profiles. There is no cross-gripper
  transfer, learning or tactile sensing.
- **Missing object attributes.** Object `material` is undeclared
  everywhere, and some shared objects have no friction value. Retrieval
  similarity is capped as a result. Nothing was invented to fill the gaps.

## How it works

```
 task declaration (object category, size, mass, friction, expected load)
        │
        ▼
 ┌──────────────────┐  initial / holding effort  ┌───────────────────────┐
 │ memory advisor   │ ─────────────────────────► │ grasp controller       │
 │ (optional)       │  or abstain → baseline     │ conventional / adaptive│
 │ SQLite history   │                            └──────────┬────────────┘
 └──────────────────┘                                       │ ROS 2 actions,
                                                            │ effort adjustments
                                              ┌─────────────▼────────────┐
                                              │ gateway + gripper adapter │
                                              │ (limits, units, deadlines)│
                                              └─────────────┬────────────┘
                                                            │ ros2_control
                                              ┌─────────────▼────────────┐
                                              │ MuJoCo: Franka Hand /     │
                                              │ Robotiq 2F-85 + object    │
                                              └─────────────┬────────────┘
                                                            │ after the trial only
                                              ┌─────────────▼────────────┐
                                              │ offline evaluator         │
                                              │ (retention criterion v2)  │
                                              └──────────────────────────┘
```

- **ROS 2 (Jazzy)** carries all control.
  - `grasping_simulation` launches each gripper model in MuJoCo through
    `mujoco_ros2_control`, with a `parallel_gripper_controller` or a
    force-limited controller.
  - `grasping_control` adds:
    - a gateway that enforces each gripper's command limits, units,
      readiness and deadlines;
    - per-gripper adapters, because the two grippers do not share commands
      or feedback;
    - the grasp applications;
    - the experience memory.
  - `grasping_interfaces` holds the message, service and action
    definitions.
- **MuJoCo** simulates the grippers, the objects and the load applied
  after the grasp.
  - The models are the vendored MuJoCo Menagerie models; see
    [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
  - The Franka Hand is commanded in N (tendon force limit) and m.
  - The Robotiq 2F-85 is commanded in N·m (actuator torque limit) and rad.
- **Evaluation** is separate from control.
  - The evaluator measures object displacement under load after each
    trial, using retention criterion v2.
  - Its labels are used only for analysis and, offline, to label the
    experience histories.

### The controllers

| Controller | What it does |
|---|---|
| **Conventional** | Opens, closes at a fixed speed and effort from a frozen per-gripper, per-category profile, then holds. |
| **Adaptive** | Starts from the conventional parameters. Watches its own finger joint positions for a potential contact, then raises the effort limit to a frozen holding effort (30 N or 3.5 N·m) in bounded, rate-limited steps through the gateway. A potential loss ends the trial and is reported; it does not re-grasp. All its rules and bounds are frozen in `adaptive_controllers.yaml`. |
| **Memory-aware** | The adaptive controller with two of its parameters set before the grasp by a memory advisor. **Initial effort** comes from similar past trials (a medoid of eligible successes). **Holding effort** is the lowest level that succeeded in every consulted holding-effort sweep. The advisor abstains, and the frozen adaptive values are used, whenever the evidence fails its gates. Every decision is written as an audit record. |

The memory code is in
`ros2_ws/src/grasping_control/grasping_control/memory/`. The frozen
histories are in `results/experience_collection/`.

## Install

Requirements: Ubuntu 24.04, ROS 2 Jazzy and Python 3.12. The setup script
installs ROS 2 (ros-base), the build and lint tools, and a `.venv` that can
see the ROS Python packages.

```bash
sudo scripts/setup_dev_environment.sh
```

```bash
source .venv/bin/activate
```

```bash
source /opt/ros/jazzy/setup.bash
```

```bash
cd ros2_ws && colcon build && source install/setup.bash && cd ..
```

[docs/tutorials/development-environment.md](docs/tutorials/development-environment.md)
explains the virtualenv and records a fresh-install check.

## Run the demos

Run these with the virtualenv active and the workspace built and sourced,
as in Install.

**Memory decision**: no simulation, a few seconds. It shows the advisor
falling back on a history of unknown outcomes and activating on a
labelled synthetic one.

```bash
python scripts/demo_memory_aware_grasping.py --output /tmp/memory_demo
```

The committed output is in
[results/memory_aware_demo/](results/memory_aware_demo/README.md).
[results/memory_aware_demo/sim_supervised/](results/memory_aware_demo/sim_supervised/README.md)
records four full ROS 2 + MuJoCo memory-aware trials.

**Rendered grasps**: MuJoCo, offscreen, about 50 s. Both grippers grasp
each shared test object. The output is PNG frames, plus MP4 if `ffmpeg`
is installed.

```bash
MUJOCO_GL=egl python -m grasping_simulation.demo --output /tmp/grasp_demo
```

**Adaptive against conventional**: the full ROS 2 + MuJoCo loop on a few
development scenarios per gripper. It takes a few minutes.

```bash
python scripts/demo_adaptive_grasping.py --output /tmp/adaptive_demo
```

`scripts/demo_conventional_grasping.py` runs the conventional application
alone. To drive the simulation interactively, with a viewer window if a
display is available:

```bash
ros2 launch grasping_simulation simulation.launch.py system:=robotiq_2f85 object:=cylinder_d50 headless:=false
```

[docs/simulation/demo.md](docs/simulation/demo.md) has the details.

## Run the tests

Static checks (ruff, mypy) and the repository tests, about one minute:

```bash
scripts/check.sh
```

The checks above, plus a build of the ROS 2 workspace and all its package
tests (unit, simulation and launch tests):

```bash
scripts/check.sh --ros
```

Each simulation test runs on its own ROS domain, so tests do not interfere
with each other or with other ROS 2 processes. CI
(`.github/workflows/ci.yml`) runs `scripts/check.sh --ros` in a fresh
Ubuntu 24.04 container on every push and pull request. It then reproduces
two committed benchmarks and repeats the timing-sensitive launch tests
three times.

## Reproducing the experiments

Each experiment was run from a frozen, hashed manifest. The experiment
reports list the exact commands, and the results are committed under
`results/`:

| Experiment | Report |
|---|---|
| Conventional baseline tuning | [conventional-controller-results.md](docs/architecture/conventional-controller-results.md) |
| Adaptive controller | [adaptive-controller-results.md](docs/architecture/adaptive-controller-results.md) |
| Simulation-supervised histories (600 trials) | [simulation-supervised-memory-results.md](docs/architecture/simulation-supervised-memory-results.md) |
| E1/E2: four-policy comparison | [comparative-evaluation-06A.md](docs/architecture/comparative-evaluation-06A.md) |
| D06B, holding-effort factorial, D06C | [memory-decision-authority-results.md](docs/architecture/memory-decision-authority-results.md) |

[docs/architecture/README.md](docs/architecture/README.md) indexes every
report.

## Repository layout

```
ros2_ws/src/       ROS 2 packages: grasping_simulation, grasping_control,
                   grasping_interfaces
simulation/        MuJoCo models, objects and scenario definitions
benchmarks/        experiment runners and offline analyses
results/           committed experiment outputs, with their provenance
docs/              architecture records, results reports, design decisions
scripts/           setup, checks and demos
tests/             repository-level tests (package tests live in ros2_ws)
research/          research specifications
```

## Future work

These are not planned. They are the natural next steps:

- A held-out check of the holding-effort decision, on objects whose
  holding-effort trials memory has not seen, with several repetitions.
- A per-load veto in the holding-effort rule. The current rule keeps 30 N
  more often than needed.
- A real outcome-confirmation source, such as an operator or a sensor, so
  that memory can learn outside simulation.
- Cross-gripper experience transfer, and more gripper types.
- Hardware validation.

## Contributing and licence

See [CONTRIBUTING.md](CONTRIBUTING.md). [MIT](LICENSE) © Aditya Bhatia.
Vendored third-party models keep their own licences; see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

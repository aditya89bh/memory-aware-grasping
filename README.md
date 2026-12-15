# memory-aware-grasping

A ROS 2-native, hardware-independent adaptive grasping framework that uses
persistent experience memory to improve the reliability of existing robotic
grippers.

> **Status (05E–05F, awaiting review): software-only, simulation-supervised
> experience memory.** The Franka Hand and the Robotiq 2F-85 run in MuJoCo
> behind ros2_control. Conventional, adaptive and memory-aware controllers
> exist, and none of them uses an added sensor. After each trial, an offline
> MuJoCo evaluator labels it under retention criterion v2. These labels are
> historical supervision for memory. They are never available to a running
> controller. This is simulation-supervised experience learning, not
> autonomous physical-world experience collection. A 300-trial development
> history per gripper (600 trials) is collected, labelled and frozen. The comparative
> experiments (E1, E2) have not been run. See
> [docs/architecture/simulation-supervised-memory-results.md](docs/architecture/simulation-supervised-memory-results.md)
> and [ADR 0006](docs/architecture/0006-software-only-simulation-supervised-memory.md).
> Earlier phases are documented in `docs/simulation/` and
> `docs/architecture/`. The external-sensing work (lasers, break-beam) is
> discontinued but preserved. Nothing in this repository should be read as a
> performance claim about the real grippers.

## Research objective

Make existing grippers more adaptive through software alone, without designing
new mechanical grippers. The project investigates whether a persistent record
of past grasp attempts (successful and unsuccessful) can be used to improve
grasp reliability, and whether that experience can be transferred between
grippers with different capabilities.

Whether memory actually improves performance is an open question that this
project is designed to test, not an assumption.

### Research areas

1. Hardware-independent gripper control
2. Adaptive gripping strategies
3. Persistent experience memory
4. Learning from successful and unsuccessful grasps
5. Transfer of gripping experience between different grippers
6. Adaptation to changing operating conditions
7. MuJoCo simulation and comparative benchmarking
8. Native ROS 2 integration

### Scope constraints

- No new mechanical gripper design; established models are reused.
- No advanced tactile intelligence and no additional physical sensors in the
  initial scope.
- No reinforcement learning in the initial implementation.
- Controllers may only use information that would also be available on
  physical hardware; simulator-only ground truth is restricted to evaluation.
- Grippers are not assumed to share commands or feedback; software is built
  around each gripper's actual capabilities.
- Every experimental claim must be backed by reproducible results.

### Initial gripper models

1. Franka Hand
2. Robotiq 2F-85

Later candidates: Robotiq 3-Finger, a soft gripper, a vacuum gripper.

## Technology stack

ROS 2 Jazzy · Python · C++ · MuJoCo · ros2_control · URDF/Xacro · TF2 ·
MoveIt 2 · RViz2 · rosbag2 · SQLite · pytest

ROS 2 is the foundation of the architecture, not an integration layer added
later.

## Development phases

| Phase | Title | Status |
|-------|-------|--------|
| P00 | Research foundation | Handled separately |
| P01 | Architecture and repository setup | Complete (reviewed) |
| P02 | ROS 2-native infrastructure | Research and architecture in progress |
| P03 | MuJoCo simulation environment | Not started |
| P04 | Franka Hand integration | Not started |
| P05 | Robotiq 2F-85 integration | Not started |
| P06 | Common gripper interface | Not started |
| P07 | Conventional gripping controller | Not started |
| P08 | Adaptive gripping controller | Not started |
| P09 | Experience memory system | Not started |
| P10 | Memory-aware gripping | Not started |
| P11 | Cross-gripper memory transfer | Not started |
| P12 | Additional gripper models | Not started |
| P13 | Wear and changing operating conditions | Not started |
| P14 | Failure detection and recovery | Not started |
| P15 | MoveIt 2 and RViz2 | Not started |
| P16 | Diagnostics and rosbag2 | Not started |
| P17 | Experimental benchmarks | Not started |
| P18 | System validation and optimisation | Not started |
| P19 | Research demonstrations and publication | Not started |

Phases are worked sequentially, each with explicit acceptance criteria and a
review before the next one begins.

## Responsibilities

- **Research and architecture** (research questions, prior-art review,
  architecture and interface specifications) are produced separately and
  delivered on `research/*` branches. Those documents are authoritative
  requirements for implementation and are not edited by implementation work.
- **Implementation** (repository setup, programming, builds, tests,
  simulation runs, debugging and implementation-level documentation) happens
  on `engineering/*` branches and is merged into `main` only after review.
- Implementation work does not invent research findings, literature
  references or performance claims; every reported result must be
  reproducible from the repository.

## Repository layout

```
docs/              architecture, design decisions, simulation, tutorials
research/          research specifications (supplied separately)
ros2_ws/src/       ROS 2 packages (colcon workspace)
simulation/        MuJoCo models, worlds and experiment configurations
memory/            experience memory (SQLite) — not yet implemented
benchmarks/        benchmark definitions and runners
tests/             repository-level tests
scripts/           developer and experiment scripts
results/           reproducible experiment outputs
videos/            demonstration recordings
```

See [docs/design-decisions/0001-repository-layout.md](docs/design-decisions/0001-repository-layout.md)
for the reasoning behind the layout.

## Development setup

Target platform: Ubuntu 24.04 with ROS 2 Jazzy (Python 3.12).

```bash
sudo scripts/setup_dev_environment.sh
source .venv/bin/activate
pre-commit install
```

Always work with `.venv` activated; see
[docs/tutorials/development-environment.md](docs/tutorials/development-environment.md)
for why, and for the fresh-environment validation record.

Run the repository checks:

```bash
scripts/check.sh
```

Additionally build and test the ROS 2 workspace (simulation tests included;
about 3 minutes):

```bash
scripts/check.sh --ros
```

Tests that start a simulation run on their own ROS domain, chosen by
`domain_coordinator`, so they do not interfere with each other or with other
ROS 2 processes on the host. A `ROS_DOMAIN_ID` already set in the
environment is respected; `DISABLE_ROS_ISOLATION=1` turns isolation off for
debugging. CI (`.github/workflows/ci.yml`) runs `scripts/check.sh --ros` in a
fresh Ubuntu 24.04 container on every push and pull request and keeps the
test reports as a workflow artifact. The same job then runs the gripper
parameter response benchmark on the committed code
(`run.py --require-clean`) and keeps its results as the
`gripper-parameter-response` artifact. A second job runs the
`grasping_control` launch tests three times in a row, to catch timing-dependent
failures.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

[MIT](LICENSE) © Aditya Bhatia

Vendored third-party models keep their own licences; see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

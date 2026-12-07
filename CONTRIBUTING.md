# Contributing

The project owner is Aditya Bhatia. Changes are reviewed before merging, and
development proceeds phase by phase (see [README.md](README.md)); each phase
has explicit acceptance criteria and is reviewed before the next one starts.

## Commits

1. One meaningful engineering task per commit. No artificial commits and no
   optimising for commit count.
2. Concise, descriptive commit messages in the imperative mood
   (for example `Add colcon workspace defaults`).
3. Commit metadata carries the human author only: no `Co-authored-by`
   trailers, and no AI tool listed as author, co-author or contributor in
   commits, documentation or project credits.
4. Do not change or spoof Git author identity.
5. Never commit secrets, credentials or tokens.
6. Never commit implementation claims that have not been tested, and never
   report performance claims without reproducible results.
7. Keep branches clean and changes reviewable.

## Code quality

- **Python:** type hints everywhere; `ruff check`, `ruff format` and
  `mypy --strict` must pass. Target Python 3.12 (ROS 2 Jazzy).
- **C++:** formatted with the repository `.clang-format` (identical to
  ament_clang_format); clang-tidy configuration in `.clang-tidy`. C++ is used
  for ros2_control controllers, hardware interfaces and other
  performance-sensitive components.
- **ROS 2 packages:** enable `ament_lint_auto` in every package; unit tests
  (gtest / pytest) for components and launch_testing integration tests for
  nodes.
- **Simulation:** regression tests for simulation behaviour; experiment
  configurations are versioned with their seeds.
- Prefer existing ROS 2 packages over re-implementing them, and add
  dependencies only when they are needed.
- Interfaces carry explicit contracts (units, frames, ranges, failure
  behaviour) and errors are reported, not swallowed.
- Controllers must not consume simulator-only information that would be
  unavailable on physical hardware.

## Local checks

```bash
source .venv/bin/activate
scripts/check.sh          # lint, type check, format check, repository tests
scripts/check.sh --ros    # additionally colcon build + colcon test
```

### pre-commit

`pre-commit install` registers a Git hook that runs the linters on each
commit. Requirements:

- The ruff, mypy and clang-format hooks are `language: system` hooks: they
  run whatever `ruff`, `mypy` and `clang-format` are on `PATH` at commit time.
  Activate the virtualenv (`source .venv/bin/activate`) before committing, and
  install `clang-format` from apt (Ubuntu 24.04 ships version 18, the same
  as the ROS 2 Jazzy tooling). If a tool is missing the hook fails rather
  than silently skipping.
- The generic file checks come from `github.com/pre-commit/pre-commit-hooks`
  and are downloaded into `~/.cache/pre-commit` on first use, which needs
  network access to github.com once.
- Hooks only check staged files. `pre-commit run --all-files` checks the
  whole tree; `scripts/check.sh` is the authoritative check and is what CI
  runs.

### clang-tidy

`.clang-tidy` defines the static-analysis checks, but clang-tidy is **not
currently executed** by `scripts/check.sh`, pre-commit or CI, because the
repository contains no first-party C++ yet. When C++ is introduced, run it
against the colcon compile database:

```bash
clang-tidy -p ros2_ws/build/<package> <source files>
```

and add it to `scripts/check.sh` and CI in the same change.

### What the current tests cover

`tests/test_repository_layout.py` checks the repository skeleton and tooling
configuration (required files and directories exist, licence, Python target
version, executable check script). It does not test any robotics
functionality. `colcon test` runs the ament linters and tests of the packages
in `ros2_ws/src`; a passing result with zero packages tests nothing.

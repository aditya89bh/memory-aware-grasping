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

`pre-commit install` runs the same linters on each commit.

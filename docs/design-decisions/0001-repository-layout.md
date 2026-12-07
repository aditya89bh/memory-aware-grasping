# 0001: Repository layout and tooling

- Status: accepted (P01 review)
- Date: 2026-12-07

## Context

The project combines ROS 2 packages (C++ and Python), MuJoCo simulation assets,
research algorithms, experiment configurations and results. The initial
layout proposal in the project brief separates these concerns at the top level.

## Decision

The proposed layout is adopted unchanged. The following additions were made
for tooling reasons:

- `ros2_ws/` is a self-contained colcon workspace. ROS 2 packages live only in
  `ros2_ws/src/`, so `colcon build` never scans simulation assets, results or
  virtualenvs. `ros2_ws/colcon_defaults.yaml` holds shared build flags,
  including `CMAKE_EXPORT_COMPILE_COMMANDS` for clang-tidy.
- `pyproject.toml` at the root configures ruff, mypy and pytest for the whole
  repository. It deliberately does not define an installable package yet:
  ROS 2 Python packages must use `ament_python` packaging, and where non-ROS
  research code (for example under `memory/`) should be packaged is decided
  when that code exists.
- Python tooling targets Python 3.12, the interpreter ROS 2 Jazzy is built
  against on Ubuntu 24.04.
- `.clang-format` is a copy of the ament_clang_format configuration so that
  local formatting and `ament_clang_format` tests agree. `.clang-tidy` enables
  the bugprone, cppcoreguidelines, modernize, performance and readability
  check groups.
- `scripts/check.sh` is the single entry point for local checks and CI.
- `.github/workflows/` contains continuous integration.
- Each skeleton directory carries a `README.md` describing its purpose, so the
  directory is tracked by Git and its intent is explicit.

## Consequences

- Linters and formatters are pinned in `requirements-dev.txt` and run from the
  same environment in pre-commit, `scripts/check.sh` and CI.
- ROS 2 packages additionally run the standard `ament_lint_auto` tests through
  `colcon test`; the repository-level checks do not replace them.
- Whether Python research code moves into ROS 2 packages or into a separate
  Python package is an open decision for P02.

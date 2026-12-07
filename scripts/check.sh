#!/usr/bin/env bash
# Run the repository's static checks and tests.
#
# Usage: scripts/check.sh            # Python/C++ checks and repository tests
#        scripts/check.sh --ros      # additionally build and test ros2_ws
#
# Expects the dev virtualenv to be active and ROS 2 Jazzy installed at
# /opt/ros/jazzy (see docs/tutorials/development-environment.md).
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

# Invoke tools through the active interpreter so that the pinned versions in
# the virtualenv are used, not whatever happens to be first on PATH.
python="${PYTHON:-python3}"

# ROS 2 Jazzy's Python packages are built for Python 3.12. Some images put a
# different python3 first on PATH, so fail early instead of producing
# confusing import errors (activate .venv, see README.md).
python_version="$("${python}" -c 'import sys; print(f"{sys.version_info[0]}.{sys.version_info[1]}")')"
if [[ "${python_version}" != "3.12" ]]; then
  echo "error: ${python} is Python ${python_version}; ROS 2 Jazzy needs 3.12." >&2
  echo "       Activate the virtualenv: source .venv/bin/activate" >&2
  exit 1
fi

run_ros=false
for arg in "$@"; do
  case "${arg}" in
    --ros) run_ros=true ;;
    *) echo "unknown argument: ${arg}" >&2; exit 2 ;;
  esac
done

# Type checking and the repository tests use ROS 2 Python packages. ROS setup scripts reference
# unset variables, so relax nounset while sourcing.
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "error: ROS 2 Jazzy not found at /opt/ros/jazzy" >&2
  exit 1
fi
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

echo "==> ruff check"
"${python}" -m ruff check .
echo "==> ruff format --check"
"${python}" -m ruff format --check .
echo "==> mypy"
"${python}" -m mypy .
echo "==> clang-format"
mapfile -t cpp_files < <(git ls-files -- '*.cpp' '*.hpp' '*.h' '*.cc')
if ((${#cpp_files[@]})); then
  clang-format --dry-run --Werror "${cpp_files[@]}"
else
  echo "no C++ sources"
fi


echo "==> pytest"
"${python}" -m pytest

if [[ "${run_ros}" == true ]]; then
  echo "==> colcon build / test"
  export COLCON_DEFAULTS_FILE="${repo_root}/ros2_ws/colcon_defaults.yaml"
  cd ros2_ws
  colcon build
  colcon test
  colcon test-result --verbose
fi

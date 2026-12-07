#!/usr/bin/env bash
# Run the repository's static checks and tests.
#
# Usage: scripts/check.sh            # Python/C++ checks and repository tests
#        scripts/check.sh --ros      # additionally build and test ros2_ws
#
# Expects the dev virtualenv to be active (see README.md). The --ros step
# expects ROS 2 Jazzy at /opt/ros/jazzy.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

# Invoke tools through the active interpreter so that the pinned versions in
# the virtualenv are used, not whatever happens to be first on PATH.
python="${PYTHON:-python3}"

run_ros=false
for arg in "$@"; do
  case "${arg}" in
    --ros) run_ros=true ;;
    *) echo "unknown argument: ${arg}" >&2; exit 2 ;;
  esac
done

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
  # ROS setup scripts reference unset variables; relax nounset while sourcing.
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
  export COLCON_DEFAULTS_FILE="${repo_root}/ros2_ws/colcon_defaults.yaml"
  cd ros2_ws
  colcon build
  colcon test
  colcon test-result --verbose
fi

#!/usr/bin/env bash
# Run one grasping_control launch test on a CPU-starved host, repeatedly.
#
# Usage: scripts/run_launch_test_starved.sh TEST [CPUS] [HOGS] [RUNS]
#   TEST  ctest name, e.g. test_adjustment_under_load_ros
#   CPUS  CPU list the test and the hogs are pinned to (default 0)
#   HOGS  busy loops sharing those CPUs with the test (default 3)
#   RUNS  repetitions (default 3)
#
# Reproduces the CPU starvation under which the launch tests failed
# intermittently on the GitHub-hosted runners (05B C18): with one core shared
# with three busy loops each process gets about a quarter of a core, while the
# simulation keeps to real time. Logs go to log/starved/. Expects the dev
# virtualenv to be active, ROS 2 Jazzy sourced and ros2_ws built. Exits
# non-zero if any run failed.
set -euo pipefail

test_name="${1:?usage: $0 TEST [CPUS] [HOGS] [RUNS]}"
cpus="${2:-0}"
hogs="${3:-3}"
runs="${4:-3}"

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}/ros2_ws"
export COLCON_DEFAULTS_FILE="${PWD}/colcon_defaults.yaml"
out="${repo_root}/log/starved"
mkdir -p "${out}"

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null || true; }
trap cleanup EXIT
for _ in $(seq 1 "${hogs}"); do
  taskset -c "${cpus}" bash -c 'while :; do :; done' &
  pids+=("$!")
done

failures=0
for run in $(seq 1 "${runs}"); do
  log="${out}/${test_name}_cpus${cpus}_hogs${hogs}_${run}.log"
  taskset -c "${cpus}" colcon test --packages-select grasping_control \
    --ctest-args -R "^${test_name}\$" > "${log}" 2>&1 || true
  if grep -q '100% tests passed' "${log}"; then
    result=PASS
  else
    result=FAIL
    failures=$((failures + 1))
  fi
  echo "${test_name} cpus=${cpus} hogs=${hogs} run ${run}: ${result} (${log})"
  grep -hE '^[0-9]+: (FAIL:|AssertionError)|slow step' "${log}" | sed 's/^[0-9]*: /  /' | head -20 || true
done
echo "${failures} of ${runs} runs failed"
[[ "${failures}" -eq 0 ]]

#!/usr/bin/env bash
# Install the development environment for memory-aware-grasping on Ubuntu 24.04.
#
# Installs ROS 2 Jazzy (ros-base), build/lint/test tooling and the repository's
# Python virtualenv. Idempotent: safe to re-run. Must run as root or with sudo.
#
# Usage: sudo scripts/setup_dev_environment.sh
#
# The project's cloud environment should run this script as its setup script
# rather than a copy of its steps (see docs/tutorials/development-environment.md).
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ "$(id -u)" -ne 0 ]]; then
  echo "run as root (sudo $0)" >&2
  exit 1
fi

# shellcheck disable=SC1091
source /etc/os-release
if [[ "${VERSION_ID}" != "24.04" ]]; then
  echo "ROS 2 Jazzy binaries require Ubuntu 24.04 (found ${PRETTY_NAME})" >&2
  exit 1
fi

export DEBIAN_FRONTEND=noninteractive

apt-get update -q
apt-get install -y -q --no-install-recommends curl ca-certificates

# ROS 2 apt repository. The repository is served over plain HTTP; packages
# are verified against the ROS signing key.
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu noble main" > /etc/apt/sources.list.d/ros2.list
apt-get update -q

# make: CMake's default generator for colcon builds (not pulled in by cmake
# when installing without recommends). g++ (with gcc): the C and C++
# compilers that rosidl needs to build grasping_interfaces (04B).
apt-get install -y -q --no-install-recommends \
  ros-jazzy-ros-base \
  ros-jazzy-ament-cmake ros-jazzy-ament-lint-auto ros-jazzy-ament-lint-common \
  ros-jazzy-ament-cmake-gtest ros-jazzy-ament-cmake-pytest ros-jazzy-ament-cmake-ros \
  ros-jazzy-launch-testing-ament-cmake \
  ros-jazzy-ament-clang-format ros-jazzy-ament-clang-tidy \
  python3-colcon-common-extensions python3-rosdep python3-pytest python3-pip python3-venv \
  make g++ shellcheck clang-format clang-tidy

# Simulation stack: MuJoCo ros2_control system interface (bundles MuJoCo 3.12.0
# via mujoco_vendor), the controllers used by the simulation and the
# description/launch tooling. See docs/design-decisions/0002-simulation-dependencies.md.
apt-get install -y -q --no-install-recommends \
  ros-jazzy-mujoco-ros2-control ros-jazzy-mujoco-ros2-control-msgs \
  ros-jazzy-mujoco-ros2-control-plugins \
  ros-jazzy-controller-manager ros-jazzy-ros2controlcli \
  ros-jazzy-joint-state-broadcaster ros-jazzy-parallel-gripper-controller \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-position-controllers ros-jazzy-control-toolbox ros-jazzy-control-msgs \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-launch-testing-ros \
  ros-jazzy-domain-bridge

# Headless offscreen rendering for MuJoCo (MUJOCO_GL=egl) via Mesa.
apt-get install -y -q --no-install-recommends libegl1 libgl1-mesa-dri

# ament_xmllint validates package.xml against http://download.ros.org/schema/.
# That server answers the HTTP/1.0 requests libxml2 makes with
# "426 Upgrade Required", so fetch the schemas with curl (HTTP/1.1), verify
# them against pinned checksums (plain HTTP, integrity from the checksums)
# and register a local copy in the system XML catalog.
apt-get install -y -q --no-install-recommends libxml2-utils
schema_dir=/usr/local/share/ros-package-schema
mkdir -p "${schema_dir}"
# package_format3.xsd is self-contained (it inlines package_common.xsd).
curl -sSfL "http://download.ros.org/schema/package_format3.xsd" \
  -o "${schema_dir}/package_format3.xsd"
echo "585201809cbf8c81ec5a4d7d84d827f4676dd62a4bc0a812da7a485dea2ad43a  ${schema_dir}/package_format3.xsd" \
  | sha256sum -c --quiet -
if [[ ! -f /etc/xml/catalog ]]; then
  mkdir -p /etc/xml
  xmlcatalog --noout --create /etc/xml/catalog
fi
xmlcatalog --noout --del "http://download.ros.org/schema/" /etc/xml/catalog || true
xmlcatalog --noout --add rewriteURI "http://download.ros.org/schema/" \
  "file://${schema_dir}/" /etc/xml/catalog

# ROS 2 Jazzy is built for Python 3.12 (Ubuntu's default). Some images point
# /usr/bin/python3 at another interpreter, which breaks rclpy; restore it.
if [[ "$(readlink -f /usr/bin/python3)" != "/usr/bin/python3.12" ]]; then
  ln -sf python3.12 /usr/bin/python3
fi

python3.12 -m venv --system-site-packages "${repo_root}/.venv"
"${repo_root}/.venv/bin/pip" install -q -r "${repo_root}/requirements-dev.txt"

echo "development environment ready: source ${repo_root}/.venv/bin/activate"

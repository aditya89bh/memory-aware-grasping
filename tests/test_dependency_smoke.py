"""
Smoke tests for the simulation dependency stack.

Check that the pinned versions in dependencies.yaml are the ones installed,
that required Python modules import, that ROS 2 packages are discoverable and
that MuJoCo runs headlessly. Requires ROS 2 Jazzy to be sourced.
"""

import os
from pathlib import Path
import re
import subprocess
import sys
from typing import Any

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
VENDOR_HEADER = Path('/opt/ros/jazzy/opt/mujoco_vendor/include/mujoco/mujoco.h')

REQUIRED_ROS_PACKAGES = (
    'mujoco_ros2_control',
    'mujoco_ros2_control_msgs',
    'mujoco_vendor',
    'controller_manager',
    'joint_state_broadcaster',
    'parallel_gripper_controller',
    'joint_trajectory_controller',
    'control_toolbox',
    'position_controllers',
    'xacro',
    'robot_state_publisher',
    # Optional policy-topic bridge to an application domain (assignment 03A).
    'domain_bridge',
)

REQUIRED_PYTHON_MODULES = (
    'mujoco',
    'numpy',
    'rclpy',
    'launch',
    'launch_ros',
    'launch_testing',
    'xacro',
    'control_msgs.action',
    'sensor_msgs.msg',
    'mujoco_ros2_control_msgs.srv',
    # Used by the gripper command gateway and its tests.
    'controller_manager_msgs.srv',
    'rcl_interfaces.srv',
    'std_srvs.srv',
    'trajectory_msgs.msg',
    'nav_msgs.msg',
)


@pytest.fixture(scope='module')
def pins() -> dict[str, Any]:
    with (REPO_ROOT / 'dependencies.yaml').open(encoding='utf-8') as stream:
        data: dict[str, Any] = yaml.safe_load(stream)
    return data


def _version_tuple(version: str) -> tuple[int, ...]:
    return tuple(int(part) for part in version.split('.'))


def test_ros_environment_is_sourced(pins: dict[str, Any]) -> None:
    assert os.environ.get('ROS_DISTRO') == pins['platform']['ros_distro'], (
        'source /opt/ros/jazzy/setup.bash before running the tests'
    )


def test_python_version(pins: dict[str, Any]) -> None:
    expected = _version_tuple(pins['platform']['python'])
    assert sys.version_info[:2] == expected


@pytest.mark.parametrize('module_name', REQUIRED_PYTHON_MODULES)
def test_python_module_imports(module_name: str) -> None:
    __import__(module_name)


def test_python_mujoco_matches_pin(pins: dict[str, Any]) -> None:
    import mujoco

    assert mujoco.__version__ == pins['mujoco']['version']


def test_python_and_vendored_mujoco_are_identical(pins: dict[str, Any]) -> None:
    import mujoco

    match = re.search(r'#define mjVERSION_HEADER (\d+)', VENDOR_HEADER.read_text(encoding='utf-8'))
    assert match is not None, f'mjVERSION_HEADER not found in {VENDOR_HEADER}'
    major, minor, patch = _version_tuple(pins['mujoco']['version'])
    expected = major * 1_000_000 + minor * 1_000 + patch
    assert int(match.group(1)) == expected
    assert mujoco.mj_version() == expected


def test_apt_versions_match_pins(pins: dict[str, Any]) -> None:
    mismatches = []
    for package, expected in pins['apt'].items():
        installed = subprocess.run(
            ['dpkg-query', '-W', '-f=${Version}', package],
            check=True,
            capture_output=True,
            text=True,
        ).stdout
        upstream_version = installed.split('-')[0]
        if upstream_version != expected:
            mismatches.append(f'{package}: pinned {expected}, installed {installed}')
    assert not mismatches, '\n'.join(mismatches)


@pytest.mark.parametrize('package', REQUIRED_ROS_PACKAGES)
def test_ros_package_is_discoverable(package: str) -> None:
    from ament_index_python.packages import get_package_share_directory

    assert Path(get_package_share_directory(package)).is_dir()


def test_mujoco_system_interface_plugin_is_registered() -> None:
    from ament_index_python.packages import get_package_share_directory

    plugin_xml = Path(get_package_share_directory('mujoco_ros2_control')) / (
        'mujoco_system_interface_plugin.xml'
    )
    text = plugin_xml.read_text(encoding='utf-8')
    assert 'mujoco_ros2_control::MujocoSystemInterface' in text
    assert 'hardware_interface::SystemInterface' in text


_FALLING_SPHERE = """
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <light pos="0 0 2"/>
    <geom type="plane" size="1 1 0.1"/>
    <body pos="0 0 0.5">
      <freejoint/>
      <geom type="sphere" size="0.05" mass="0.1" rgba="0.8 0.2 0.2 1"/>
    </body>
  </worldbody>
</mujoco>
"""


def test_mujoco_steps_headlessly_and_deterministically() -> None:
    import mujoco
    import numpy as np
    from numpy.typing import NDArray

    model = mujoco.MjModel.from_xml_string(_FALLING_SPHERE)

    def run() -> NDArray[np.float64]:
        data = mujoco.MjData(model)
        for _ in range(500):
            mujoco.mj_step(model, data)
        qpos: NDArray[np.float64] = np.array(data.qpos, dtype=np.float64)
        return qpos

    first, second = run(), run()
    assert np.all(np.isfinite(first))
    # The sphere fell from 0.5 m and came to rest on the plane (radius 0.05 m).
    assert first[2] == pytest.approx(0.05, abs=2e-3)
    np.testing.assert_array_equal(first, second)


def test_mujoco_renders_offscreen_with_egl() -> None:
    # MUJOCO_GL must be set before mujoco is imported, so render in a child
    # process with a clean environment for that variable.
    script = (
        'import mujoco\n'
        f'm = mujoco.MjModel.from_xml_string({_FALLING_SPHERE!r})\n'
        'd = mujoco.MjData(m)\n'
        'mujoco.mj_forward(m, d)\n'
        'with mujoco.Renderer(m, 48, 64) as r:\n'
        '    r.update_scene(d)\n'
        '    img = r.render()\n'
        'assert img.shape == (48, 64, 3), img.shape\n'
        'assert img.max() > 0\n'
        "print('rendered')\n"
    )
    result = subprocess.run(
        [sys.executable, '-c', script],
        env={**os.environ, 'MUJOCO_GL': 'egl'},
        capture_output=True,
        text=True,
        timeout=120,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert 'rendered' in result.stdout

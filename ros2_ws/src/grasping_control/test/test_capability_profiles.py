# Copyright 2026 Aditya Bhatia
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.
"""
The simulated gripper profiles (config/capabilities.yaml).

Checks what the profiles must state about the simulation: which inputs each
backend accepts, which observations exist, and that look-alike quantities
(finger position and aperture, actuator effort and grasp force, simulated
torque and motor current) are kept apart.
"""

from pathlib import Path

from grasping_control.capabilities import Observation, QUANTITY_DIMENSIONS, UNIT_DIMENSIONS
from grasping_control.limits import load_limits
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
GRIPPERS = ('franka_hand', 'robotiq_2f85')


@pytest.fixture(scope='module')
def profiles() -> dict[str, dict[str, object]]:
    with (CONFIG / 'capabilities.yaml').open(encoding='utf-8') as stream:
        data: dict[str, dict[str, dict[str, object]]] = yaml.safe_load(stream)
    return data['profiles']


def _quantities(profiles: dict[str, dict[str, object]], gripper: str) -> dict[str, dict[str, str]]:
    quantities = profiles[gripper]['quantities']
    assert isinstance(quantities, dict)
    return quantities


def test_both_simulated_grippers_are_described(profiles: dict[str, dict[str, object]]) -> None:
    assert set(profiles) == set(GRIPPERS)
    for gripper in GRIPPERS:
        quantities = _quantities(profiles, gripper)
        assert set(quantities) == set(QUANTITY_DIMENSIONS)
        for name, quantity in quantities.items():
            assert quantity['unit'] in UNIT_DIMENSIONS, (gripper, name)
            assert Observation(quantity['observation'])
            assert quantity['command'] in ('native', 'translated', 'none'), (gripper, name)


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_native_quantities_match_the_command_limits(
    profiles: dict[str, dict[str, object]], gripper: str
) -> None:
    limits = load_limits(CONFIG / 'grippers.yaml')[gripper]
    assert profiles[gripper]['joint'] == limits.joint
    quantities = _quantities(profiles, gripper)
    for name, allowed in (
        ('position', limits.position),
        ('speed', limits.speed),
        ('effort', limits.effort),
    ):
        assert allowed is not None
        assert quantities[name]['unit'] == allowed.unit, (gripper, name)


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_the_servo_backend_takes_position_only(
    profiles: dict[str, dict[str, object]], gripper: str
) -> None:
    backends: dict[str, dict[str, list[str]]]
    backends = profiles[gripper]['backends']  # type: ignore[assignment]
    natives = {name: backend['native'] for name, backend in backends.items()}
    assert natives == {
        'trajectory': ['position', 'speed', 'effort'],
        'parallel_gripper': ['position'],
    }
    # Both backends support the same application operations; hold and stop
    # are unsupported until validated.
    for backend in backends.values():
        assert backend['operations'] == ['open', 'move', 'grasp', 'release']
    unsupported: dict[str, str]
    unsupported = profiles[gripper]['unsupported_operations']  # type: ignore[assignment]
    assert set(unsupported) == {'hold', 'stop'}


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_no_measurement_is_claimed_that_the_simulation_lacks(
    profiles: dict[str, dict[str, object]], gripper: str
) -> None:
    quantities = _quantities(profiles, gripper)
    # Joint velocity and actuator effort are NaN in /joint_states; their
    # simulator values are evaluator data.
    for name in ('speed', 'effort', 'grasp_force', 'object_pose'):
        assert quantities[name]['observation'] == 'evaluator_only', (gripper, name)
    for name in ('motor_current', 'object_detected'):
        assert quantities[name]['observation'] == 'unavailable', (gripper, name)
        assert quantities[name]['command'] == 'none', (gripper, name)
    assert quantities['grasp_force']['command'] == 'none'
    assert quantities['position']['observation'] == 'observable'


def test_look_alike_quantities_differ(profiles: dict[str, dict[str, object]]) -> None:
    franka = _quantities(profiles, 'franka_hand')
    robotiq = _quantities(profiles, 'robotiq_2f85')
    # A finger position is not the aperture; the Franka measures both fingers.
    assert franka['aperture']['observation'] == 'observable'
    assert 'finger_joint2' in franka['aperture']['source']
    # The Robotiq reports one driver angle; its aperture is a calibrated estimate.
    assert robotiq['aperture']['observation'] == 'estimated'
    assert robotiq['aperture_speed']['command'] == 'none'
    # Effort limits are actuator limits in the joint's unit, not grasp forces.
    assert franka['effort']['unit'] == 'N'
    assert robotiq['effort']['unit'] == 'N*m'
    assert robotiq['grasp_force']['unit'] == 'N'
    assert robotiq['motor_current']['unit'] == 'A'

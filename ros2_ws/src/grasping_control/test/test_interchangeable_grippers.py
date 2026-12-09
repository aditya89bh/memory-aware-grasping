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
Both grippers are interchangeable behind the common application interface.

One policy, written once against ``GripperProtocol``, runs unchanged on
every gripper and backend. Gripper-specific code stays in the adapters and
the factory (grasping_control.application.grippers).
"""

import ast
from collections.abc import Callable
from pathlib import Path

from grasping_control.adapters.common import ReadingStatus
from grasping_control.application.grippers import create_session
from grasping_control.application.protocol import (
    CommandHandle,
    GripperProtocol,
    OperationRefusedError,
    UnsupportedOperationError,
)
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    NativeParameter,
    Operation,
)
from grasping_control.application.testing import FakeObservations, FakeTransport
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
PAIRS = [
    ('franka_hand', 'trajectory'),
    ('franka_hand', 'parallel_gripper'),
    ('robotiq_2f85', 'trajectory'),
    ('robotiq_2f85', 'parallel_gripper'),
]
JOINTS = {
    'franka_hand': ('finger_joint1', 'finger_joint2'),
    'robotiq_2f85': ('left_driver_joint',),
}
OPEN = {'franka_hand': (0.04, 0.04), 'robotiq_2f85': (0.0,)}


def open_and_grasp(gripper: GripperProtocol, closing: float) -> list[CommandResult]:
    """
    Open, then grasp at ``closing`` m: a gripper-agnostic policy.

    Uses only the protocol and the discovered capabilities: speed and effort
    are the gripper's own defaults, stated in its own semantics.
    """
    capabilities = gripper.get_capabilities()
    parameters = capabilities.parameters
    speed = effort = None
    if 'speed' in parameters and 'effort' in parameters:
        speed_support, effort_support = parameters['speed'], parameters['effort']
        assert speed_support.semantic and effort_support.semantic
        assert speed_support.default is not None and effort_support.default is not None
        speed = NativeParameter(speed_support.default, speed_support.unit, speed_support.semantic)
        effort = NativeParameter(
            effort_support.default, effort_support.unit, effort_support.semantic
        )

    def grasp() -> CommandHandle:
        return gripper.grasp(closing, speed, effort)

    starts: list[Callable[[], CommandHandle]] = [gripper.open, grasp]
    results = []
    for start in starts:
        handle = start()
        _gateway_succeeds(gripper)
        result = handle.result()
        assert result is not None
        results.append(result)
    return results


def _gateway_succeeds(gripper: object) -> None:
    # The fake transport stands for the gateway: it accepts and succeeds.
    transport = gripper.transport  # type: ignore[attr-defined]
    transport.sent[-1].succeed(reached=False, stalled=True)


def _session(gripper: str, backend: str) -> GripperProtocol:
    observations = FakeObservations(time=1.0)
    observations.set_positions(JOINTS[gripper], OPEN[gripper])
    return create_session(
        CATALOG, gripper, backend, FakeTransport(), observations, config_dir=CONFIG
    )


@pytest.mark.parametrize('gripper, backend', PAIRS)
def test_one_policy_runs_on_every_gripper(gripper: str, backend: str) -> None:
    session = _session(gripper, backend)
    assert isinstance(session, GripperProtocol)
    results = open_and_grasp(session, 0.03)
    assert [r.request.operation for r in results] == [Operation.OPEN, Operation.GRASP]
    assert all(r.status is ExecutionStatus.SUCCEEDED for r in results)
    grasp = results[1].resolved
    assert grasp is not None and grasp.aperture_m == 0.03
    # Native translation differs per gripper; the policy did not see it.
    joint = JOINTS[gripper][0]
    assert grasp.native.joint == joint
    if backend == 'trajectory':
        assert grasp.speed is not None and grasp.effort is not None
        assert grasp.native.speed == grasp.speed.value
    else:
        assert grasp.native.speed is None and grasp.native.effort is None


@pytest.mark.parametrize('gripper, backend', PAIRS)
def test_discovery_and_observation_are_uniform(gripper: str, backend: str) -> None:
    session = _session(gripper, backend)
    capabilities = session.get_capabilities()
    assert (capabilities.gripper_id, capabilities.backend_id) == (gripper, backend)
    assert capabilities.available_observations() == ['position', 'aperture']
    snapshot = session.get_observations()
    aperture = snapshot.observation['aperture']
    expected = ReadingStatus.MEASURED if gripper == 'franka_hand' else ReadingStatus.ESTIMATED
    assert aperture.status is expected and aperture.unit == 'm'
    assert aperture.value == pytest.approx(capabilities.parameters['aperture'].limits.high)


@pytest.mark.parametrize('gripper, backend', PAIRS)
def test_unsupported_operations_are_rejected(gripper: str, backend: str) -> None:
    session = _session(gripper, backend)
    for operation in (session.hold, session.stop):
        with pytest.raises(UnsupportedOperationError):
            operation()
    with pytest.raises(OperationRefusedError):
        session.move(1.0)  # wider than either gripper opens
    assert session.transport.sent == []  # type: ignore[attr-defined]


# Modules allowed to name a specific gripper's adapter.
GRIPPER_SPECIFIC = {'grippers.py'}


def _imported(path: Path) -> set[str]:
    names: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding='utf-8'))):
        if isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module)
        elif isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
    return names


def test_application_code_has_no_gripper_branches() -> None:
    files = sorted((PACKAGE / 'grasping_control' / 'application').rglob('*.py'))
    assert files
    for path in files:
        if path.name in GRIPPER_SPECIFIC:
            continue
        imported = _imported(path)
        assert 'grasping_control.adapters.franka' not in imported, path
        assert 'grasping_control.adapters.robotiq' not in imported, path
        text = path.read_text(encoding='utf-8')
        # No branching on a gripper's name either.
        assert "'franka_hand'" not in text and "'robotiq_2f85'" not in text, path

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
"""Hold, stop and release: explicit refusals, validation gate, explicit release."""

from dataclasses import replace
from pathlib import Path

from grasping_control.adapters.franka import FINGER_JOINTS, FrankaHandAdapter
from grasping_control.application.capabilities import ApplicationCapabilities
from grasping_control.application.grippers import create_session
from grasping_control.application.operations import blocker, FINDINGS, VALIDATED
from grasping_control.application.protocol import (
    GripEngagedError,
    RecoveryRequiredError,
    UnsupportedOperationError,
)
from grasping_control.application.records import ExecutionStatus, Operation
from grasping_control.application.session import GatewayResponse, GripperSession
from grasping_control.application.state import SessionState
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


class _Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def _session(gripper: str, backend: str) -> tuple[GripperSession, FakeTransport]:
    transport, observations = FakeTransport(), FakeObservations(time=5.0)
    session = create_session(CATALOG, gripper, backend, transport, observations, config_dir=CONFIG)
    session.clock = _Clock()
    if gripper == 'franka_hand':
        observations.set_positions(FINGER_JOINTS, (0.03, 0.03))
    else:
        observations.set_positions(('left_driver_joint',), (0.4,))
    return session, transport


def _state(session: GripperSession) -> SessionState:
    return session.state.state


@pytest.mark.parametrize('gripper, backend', PAIRS)
def test_hold_and_stop_are_refused_with_their_blockers(gripper: str, backend: str) -> None:
    session, transport = _session(gripper, backend)
    with pytest.raises(UnsupportedOperationError, match='hold is not supported: not validated'):
        session.hold(1.0)
    with pytest.raises(UnsupportedOperationError, match='cancel its handle: not a stop') as stop:
        session.stop()
    assert 'deactivating a controller' in str(stop.value)
    assert stop.value.result is not None
    assert stop.value.result.status is ExecutionStatus.REJECTED
    assert transport.sent == [] and _state(session) is SessionState.IDLE
    capabilities = session.get_capabilities()
    assert set(capabilities.supported_operations()) == set(VALIDATED)


def test_a_profile_cannot_advertise_an_unvalidated_operation() -> None:
    profile = CATALOG.get('franka_hand', 'parallel_gripper')
    claimed = replace(
        profile, operations=(*profile.operations, 'hold', 'stop'), unsupported_operations={}
    )
    assert claimed.supports('hold') and claimed.supports('stop')
    capabilities = ApplicationCapabilities.from_adapter(FrankaHandAdapter(claimed))
    for operation in (Operation.HOLD, Operation.STOP):
        support = capabilities.operations[operation]
        assert not support.supported
        assert support.reason.startswith('not validated by the application: ')
        assert blocker(operation) == FINDINGS[operation].blocker != ''
    assert all(blocker(operation) == '' for operation in VALIDATED)


def test_the_findings_are_recorded() -> None:
    assert FINDINGS[Operation.RELEASE].supported
    assert not FINDINGS[Operation.HOLD].supported and not FINDINGS[Operation.STOP].supported
    assert 'not a stop' in FINDINGS[Operation.STOP].blocker
    repository = PACKAGE.parents[2]
    for finding in FINDINGS.values():
        for evidence in finding.evidence:
            base = repository if evidence.startswith('docs/') else PACKAGE
            assert (base / evidence).is_file(), evidence


def _fail_every_way(session: GripperSession, transport: FakeTransport) -> None:
    """Grasp, then end commands by timeout, cancellation and lost responses."""
    session.grasp(0.0)
    transport.sent[-1].callbacks.accepted()
    transport.sent[-1].callbacks.finished(
        GatewayResponse(6, False, True, 0.02, 'execution_failed', 'stalled')
    )
    handle = session.release()
    transport.sent[-1].callbacks.accepted()
    handle.cancel()
    transport.sent[-1].callbacks.cancel_response(True)
    transport.sent[-1].callbacks.finished(GatewayResponse(5, False, False, 0.02, 'canceled'))
    clock = session.clock
    assert isinstance(clock, _Clock)
    clock.now += 1.1  # past the settle bound, with no fresh readings
    session.poll()
    assert _state(session) is SessionState.RECOVERY_REQUIRED  # motion not verified


def test_release_is_never_automatic() -> None:
    session, transport = _session('franka_hand', 'parallel_gripper')
    _fail_every_way(session, transport)
    assert len(transport.sent) == 2  # the grasp and the explicit release, nothing else
    assert session.engaged  # the release did not complete
    with pytest.raises(RecoveryRequiredError):
        session.release()  # not even release bypasses recovery
    assert len(transport.sent) == 2


def test_after_a_grasp_only_release_is_accepted() -> None:
    session, transport = _session('robotiq_2f85', 'trajectory')
    session.grasp(0.0)
    transport.sent[0].callbacks.accepted()
    transport.sent[0].callbacks.finished(GatewayResponse(4, True, False, 0.7, 'succeeded'))
    with pytest.raises(GripEngagedError):
        session.open()
    session.release()
    widest = session.get_capabilities().parameters['aperture'].limits.high
    released = transport.sent[1].command
    assert released.position == pytest.approx(session.adapter.native_command(widest).position)
    transport.sent[1].succeed()
    assert not session.engaged and _state(session) is SessionState.IDLE


def test_the_application_never_switches_controllers() -> None:
    """Controller deactivation is not a stop: no application module can reach it."""
    application = PACKAGE / 'grasping_control' / 'application'
    for path in sorted(application.glob('*.py')):
        text = path.read_text()
        for token in ('SwitchController', 'switch_controller', 'controller_manager'):
            assert token not in text, f'{path.name} uses {token}'

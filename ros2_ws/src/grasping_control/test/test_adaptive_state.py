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
"""The adaptive controller's state machine (04B C14)."""

from grasping_control.application.adaptive_state import (
    AdaptiveState,
    AdaptiveStateMachine,
    RECOVERY,
    TERMINAL,
    Termination,
    TransitionError,
    TRANSITIONS,
)
import pytest

S = AdaptiveState


def _path(*states: AdaptiveState) -> AdaptiveStateMachine:
    machine = AdaptiveStateMachine()
    for index, state in enumerate(states):
        machine.to(state, f'step {index}', float(index), float(index))
    return machine


def test_the_nominal_path_with_an_adjustment() -> None:
    machine = _path(
        S.OPENING, S.APPROACHING, S.POTENTIAL_CONTACT, S.OBSERVING, S.ADJUSTING, S.OBSERVING
    )
    machine.end(Termination.WINDOW_ELAPSED, 'observed', 6.0, 6.0)
    assert machine.state is S.COMPLETED and machine.ended
    assert [t.target for t in machine.history][-1] is S.COMPLETED
    assert machine.history[0].to_dict() == {
        'from': 'initialising',
        'to': 'opening',
        'reason': 'step 0',
        'stamp': 0.0,
        'monotonic': 0.0,
    }


def test_a_free_motion_speed_change_stays_in_approaching() -> None:
    machine = _path(S.OPENING, S.APPROACHING, S.APPROACHING)
    assert machine.state is S.APPROACHING


@pytest.mark.parametrize(
    ('path', 'forbidden'),
    [
        ((), S.APPROACHING),  # no closing before opening
        ((S.OPENING, S.APPROACHING, S.POTENTIAL_CONTACT), S.APPROACHING),  # no restart
        ((S.OPENING, S.APPROACHING, S.POTENTIAL_CONTACT), S.ADJUSTING),  # settle first
        ((S.OPENING, S.APPROACHING), S.OBSERVING),  # no contact
        ((S.OPENING, S.APPROACHING, S.POTENTIAL_CONTACT, S.OBSERVING), S.OPENING),  # no release
    ],
)
def test_forbidden_transitions(path: tuple[AdaptiveState, ...], forbidden: AdaptiveState) -> None:
    machine = _path(*path)
    with pytest.raises(TransitionError, match='not allowed'):
        machine.to(forbidden, 'x', None, 0.0)
    assert machine.state is (path[-1] if path else S.INITIALISING)


def test_terminal_states_are_final_and_reached_only_by_end() -> None:
    machine = _path(S.OPENING)
    with pytest.raises(TransitionError, match='end'):
        machine.to(S.COMPLETED, 'x', None, 0.0)
    machine.end(Termination.COMMAND_FAILED, 'open timed out', None, 1.0)
    for state in S:
        with pytest.raises(TransitionError):
            machine.to(state, 'x', None, 2.0)
    assert all(not TRANSITIONS[state] for state in TERMINAL)


@pytest.mark.parametrize('termination', list(Termination))
def test_terminations_map_to_one_terminal_state(termination: Termination) -> None:
    machine = _path(S.OPENING, S.APPROACHING, S.POTENTIAL_CONTACT, S.OBSERVING)
    machine.end(termination, 'why', 3.0, 3.0)
    expected = S.RECOVERY_REQUIRED if termination in RECOVERY else S.COMPLETED
    assert machine.state is expected and machine.termination is termination
    assert machine.history[-1].reason.startswith(termination.value)


def test_unresolved_terminations_require_recovery() -> None:
    assert {t.value for t in RECOVERY} == {
        'execution_unresolved',
        'communication_failure',
        'invalid_observations',
        'potential_loss',
        'max_duration',
    }

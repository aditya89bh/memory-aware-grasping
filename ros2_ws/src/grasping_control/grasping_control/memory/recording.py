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
Optional experience recording beside the application's trial records (C37).

Disabled by default: the conventional node records experiences only with
its ``experience_db`` parameter, the adaptive benchmark only with
``--experience-db``. When enabled, the recorder runs **after** a trial
has finished and its record has been written: it converts a copy of the
record and stores it. It cannot influence a decision:

- no controller holds a reference to it or to the store;
- it reads the finished record only (a deep copy), never the session;
- it never raises: a record that cannot be converted, a duplicate or a
  database error is reported (``RecordingReport``) and logged, and the
  trial, its record and the next trial are unaffected.

A memory-aware trial names the decision that chose (or declined to
choose) its initial parameters (05A C20). Once its experience is stored,
the recorder links the decision to it in the store's audit trail
(``link_execution``), with the parameter source and the application's
outcome label. A link that fails is reported, never raised.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
import copy
from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from grasping_control.memory.context import ContextValue
from grasping_control.memory.conversion import convert
from grasping_control.memory.experience import Experience, ExperienceError
from grasping_control.memory.store import ExperienceStore, StoreError


@runtime_checkable
class ExecutionLog(Protocol):
    """A store that links memory decisions to the trials that executed them."""

    def link_execution(self, decision_ref: str, experience: Experience) -> bool:
        """Record that ``experience`` executed the decision."""
        ...


@dataclass(frozen=True)
class RecordingReport:
    """What recording one trial did."""

    status: str  # inserted, already_stored or not_recorded
    experience_id: str = ''
    reason: str = ''
    decision_ref: str = ''  # the memory decision the trial executed, if any
    decision_linked: bool = False


class ExperienceRecorder:
    """Converts finished trial records into experiences and stores them."""

    def __init__(
        self,
        store: ExperienceStore,
        environment: Mapping[str, ContextValue] | None = None,
        log: Callable[[str], object] | None = None,
    ) -> None:
        """Record into ``store``; ``environment`` is what the deployment declares."""
        self.store = store
        self.environment = dict(environment or {})
        self._log = log or (lambda _message: None)
        self.reports: list[RecordingReport] = []

    def record(self, trial_record: Mapping[str, object]) -> RecordingReport:
        """Store the experience of a finished trial record; never raise."""
        try:
            experience = convert(copy.deepcopy(dict(trial_record)), self.environment)
            status = self.store.insert(experience).value
            report = self._link(
                trial_record, RecordingReport(status, experience.experience_id), experience
            )
        except (ExperienceError, StoreError) as error:
            report = RecordingReport('not_recorded', reason=f'{type(error).__name__}: {error}')
            self._log(f'experience not recorded: {report.reason}')
        except Exception as error:
            report = RecordingReport('not_recorded', reason=f'{type(error).__name__}: {error}')
            self._log(f'experience not recorded (unexpected): {report.reason}')
        self.reports.append(report)
        return report

    def _link(
        self, trial_record: Mapping[str, object], report: RecordingReport, experience: Experience
    ) -> RecordingReport:
        reference = decision_ref_of(trial_record)
        if not reference:
            return report
        if not isinstance(self.store, ExecutionLog):
            reason = 'the store keeps no decision audit trail'
            self._log(f'decision {reference} not linked: {reason}')
            return RecordingReport(report.status, report.experience_id, reason, reference)
        try:
            self.store.link_execution(reference, experience)
        except StoreError as error:
            reason = f'decision not linked: {type(error).__name__}: {error}'
            self._log(reason)
            return RecordingReport(report.status, report.experience_id, reason, reference)
        return RecordingReport(report.status, report.experience_id, '', reference, True)


def decision_ref_of(trial_record: Mapping[str, object]) -> str:
    """Return the memory decision a trial record names ('' for none)."""
    policy = trial_record.get('policy')
    if not isinstance(policy, Mapping):
        return ''
    decision = policy.get('memory_decision')
    if not isinstance(decision, Mapping):
        return ''
    reference = decision.get('decision_ref')
    nested = decision.get('decision')  # a fallback keeps the advisor's decision
    if not reference and isinstance(nested, Mapping):
        reference = nested.get('decision_ref')
    return str(reference) if reference else ''

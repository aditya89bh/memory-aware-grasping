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
The holding-effort decision (06B step 3), ``memory-hold/1``.

The initial-effort decision (``recommendation``) selects one observed
tuple. The **holding effort** is decided separately, from hold sweeps
(``hold_evidence``): one development context at one initial effort,
executed at each declared holding effort. Rule ``lowest_sufficient_hold``
of the selection configuration (schema 3, ``HoldRule``):

1. the as-of histories of every hold source (each a frozen history the
   pinned hold index names by SHA-256; any other history is refused),
   pooled, are ranked against the query exactly as in retrieval, with
   no top-k cut;
2. an experience is considered only if its score and coverage pass the
   rule's gates **and** it is qualified hold evidence in the index
   (valid label, executed at its target, complete sweep);
3. a sweep is usable only if every one of its levels was considered;
   sweeps are ordered by similarity (their lowest level score), then id;
   the nearest ``sweeps`` are consulted; fewer than ``min_sweeps``: the
   decision **abstains**;
4. the recommended holding effort is the **lowest level at which every
   consulted sweep succeeded**; a failure at a level in any consulted
   sweep vetoes that level. No level survives: abstain;
5. the level must lie in the enabled holding-effort bound for the
   gripper, intersected with the frozen effort range: otherwise abstain.

Abstaining keeps the baseline holding effort and records why. The level
recommended may equal the baseline (memory then changes nothing) or be
higher (memory raises the hold).

Assumption (documented, departs from the observed-tuple principle of the
initial-effort decision): the holding effort is **separable** from the
initial effort. The 06B factorial showed the retention outcome of a hold
level independent of the initial effort; a sweep at one initial effort
is therefore taken as evidence for a trial run at another, and the hold
level is combined with an initial effort chosen independently. A tuple
so formed need not have been executed as such.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, replace
from typing import Protocol

from grasping_control.memory.compatibility import CompatibilityRules
from grasping_control.memory.history import history_as_of, HistorySnapshot, HistorySource
from grasping_control.memory.hold_evidence import HoldEvidenceIndex
from grasping_control.memory.parameters import Baseline
from grasping_control.memory.retrieval import retrieve
from grasping_control.memory.scoring import GraspQuery
from grasping_control.memory.selection_config import SelectionConfig

HOLD_VERSION = 'memory-hold/1'
RECOMMENDED, ABSTAINED = 'recommended', 'abstained'


class HoldSource(HistorySource, Protocol):
    """A frozen history that names its content (``freeze.FrozenHistory``)."""

    @property
    def sha256(self) -> str:
        """Return the frozen database's SHA-256."""
        ...


@dataclass(frozen=True)
class ConsultedSweep:
    """One complete hold sweep the decision consulted."""

    sweep_id: str
    similarity: float  # the lowest score among its levels
    initial_effort: float
    outcomes: dict[float, str]  # level -> success or failure
    experiences: dict[float, str]  # level -> experience id

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'sweep_id': self.sweep_id,
            'similarity': self.similarity,
            'initial_effort': self.initial_effort,
            'outcomes': {f'{k:g}': v for k, v in sorted(self.outcomes.items())},
            'experiences': {f'{k:g}': v for k, v in sorted(self.experiences.items())},
        }


@dataclass(frozen=True)
class HoldDecision:
    """The holding effort for one trial and how it was decided."""

    status: str  # recommended or abstained
    baseline: float | None
    hold_effort: float | None  # the recommended level (None: abstained)
    unit: str
    reasons: tuple[str, ...]
    consulted: tuple[ConsultedSweep, ...] = ()
    considered: int = 0  # qualified experiences within the gates
    partial_sweeps: int = 0  # sweeps with some level outside the gates
    levels: dict[float, str] | None = None  # level -> sufficient or why vetoed
    identity: dict[str, object] | None = None
    version: str = HOLD_VERSION

    @property
    def recommended(self) -> bool:
        """Return whether memory decided the holding effort."""
        return self.status == RECOMMENDED

    @property
    def changes(self) -> bool:
        """Return whether the decision changes the baseline holding effort."""
        return (
            self.recommended
            and self.hold_effort is not None
            and self.baseline is not None
            and abs(self.hold_effort - self.baseline) > 1e-12
        )

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'version': self.version,
            'status': self.status,
            'baseline': self.baseline,
            'hold_effort': self.hold_effort,
            'unit': self.unit,
            'changes_baseline': self.changes,
            'reasons': list(self.reasons),
            'considered': self.considered,
            'partial_sweeps': self.partial_sweeps,
            'consulted': [s.to_dict() for s in self.consulted],
            'levels': (
                None
                if self.levels is None
                else {f'{k:g}': v for k, v in sorted(self.levels.items())}
            ),
            'identity': dict(self.identity or {}),
        }


def decide_hold(
    sources: Sequence[HoldSource],
    query: GraspQuery,
    baseline: Baseline,
    config: SelectionConfig,
    index: HoldEvidenceIndex,
    rules: CompatibilityRules | None = None,
) -> HoldDecision:
    """Return the holding effort for the trial ``query`` describes, or an abstention."""
    gripper = baseline.gripper
    base = baseline.parameters.hold_effort
    unit = baseline.parameters.effort_unit
    identity: dict[str, object] = {
        'config': config.identity(),
        'rule': config.hold.to_dict() if config.hold else None,
        'index': index.identity(),
        'sources': sorted(s.sha256 for s in sources),
    }

    def abstain(reason: str, **stages: object) -> HoldDecision:
        return HoldDecision(
            ABSTAINED,
            base,
            None,
            unit,
            (reason,),
            identity=identity,
            **stages,  # type: ignore[arg-type]
        )

    rule = config.hold
    if rule is None:
        return abstain('the selection configuration declares no holding-effort rule')
    bound = config.bounds.get('hold_effort')
    if bound is None or not bound.enabled:
        return abstain('the holding-effort bound is disabled')
    levels = index.levels.get(gripper)
    if not levels:
        return abstain(f'the hold index declares no levels for {gripper}')
    try:
        unnamed = [s.sha256 for s in sources if not index.names(gripper, s.sha256)]
        if unnamed or not sources:
            return abstain(
                'hold sources not named by the hold index: '
                + (', '.join(h[:12] for h in unnamed) or 'none given')
            )
        snapshot = _pooled(sources, query)
        ranked = retrieve(
            query, snapshot, replace(config, k=max(1, len(snapshot.trials))), rules
        ).retrieved
    except Exception as error:
        return abstain(f'hold memory unavailable: {type(error).__name__}: {error}')
    found: dict[str, dict[float, tuple[str, float, str]]] = {}
    considered = 0
    for item in ranked:
        if item.score.score < rule.min_similarity or item.score.coverage < rule.min_coverage:
            continue
        evidence = index.evidence(item.experience_id)
        if evidence is None or not evidence.qualified or evidence.sweep.gripper != gripper:
            continue
        considered += 1
        found.setdefault(evidence.sweep.sweep_id, {})[evidence.level] = (
            item.experience_id,
            item.score.score,
            evidence.status,
        )
    usable: list[ConsultedSweep] = []
    partial = 0
    for sweep_id, by_level in found.items():
        sweep = index.sweeps[sweep_id]
        if set(by_level) != set(levels):
            partial += 1
            continue
        usable.append(
            ConsultedSweep(
                sweep_id,
                min(s for _, s, _ in by_level.values()),
                sweep.initial_effort,
                {level: status for level, (_, _, status) in by_level.items()},
                {level: eid for level, (eid, _, _) in by_level.items()},
            )
        )
    usable.sort(key=lambda s: (-s.similarity, s.sweep_id))
    consulted = tuple(usable[: rule.sweeps])
    stages: dict[str, object] = {
        'consulted': consulted,
        'considered': considered,
        'partial_sweeps': partial,
    }
    if len(consulted) < rule.min_sweeps:
        return abstain(
            f'{len(consulted)} complete hold sweep(s) within the gates; '
            f'{rule.min_sweeps} required',
            **stages,
        )
    verdicts: dict[float, str] = {}
    chosen: float | None = None
    for level in levels:
        failed = [s.sweep_id for s in consulted if s.outcomes[level] != 'success']
        if failed:
            verdicts[level] = f'vetoed: failure in {len(failed)} of {len(consulted)} sweeps'
        else:
            verdicts[level] = f'sufficient in all {len(consulted)} sweeps'
            if chosen is None:
                chosen = level
    stages['levels'] = verdicts
    if chosen is None:
        return abstain('no holding effort succeeded in every consulted sweep', **stages)
    limits = bound.ranges.get(gripper)
    if limits is None or limits.unit != unit:
        return abstain(f'no holding-effort range for {gripper} in {unit}', **stages)
    low = max(limits.minimum, baseline.effort_min)
    high = min(limits.maximum, baseline.effort_max)
    if not low - 1e-9 <= chosen <= high + 1e-9:
        return abstain(f'{chosen:g} {unit} is outside [{low:g}, {high:g}]', **stages)
    reason = (
        f'lowest holding effort sufficient in all {len(consulted)} nearest complete sweeps: '
        f'{chosen:g} {unit} (baseline {base if base is None else f"{base:g}"} {unit})'
    )
    return HoldDecision(
        RECOMMENDED,
        base,
        chosen,
        unit,
        (reason,),
        consulted,
        considered,
        partial,
        verdicts,
        identity,
    )


def _pooled(sources: Sequence[HoldSource], query: GraspQuery) -> HistorySnapshot:
    """Return the as-of histories of every source, pooled into one snapshot."""
    trials = []
    excluded: dict[str, int] = {}
    future = 0
    seen: set[str] = set()
    for source in sources:
        snapshot = history_as_of(source, query.decision_time, None, query.trial_ref)
        for trial in snapshot.trials:
            eid = trial.experience.experience_id
            if eid in seen:
                raise ValueError(f'experience {eid} is in more than one hold source')
            seen.add(eid)
            trials.append(trial)
        for reason, count in snapshot.excluded.items():
            excluded[reason] = excluded.get(reason, 0) + count
        future += snapshot.future_confirmations
    return HistorySnapshot(
        decision_time=query.decision_time,
        current_trial_ref=query.trial_ref,
        trials=tuple(trials),
        excluded=excluded,
        future_confirmations=future,
    )

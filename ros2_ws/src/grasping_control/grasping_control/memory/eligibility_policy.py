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
Versioned eligibility policies (05F C11, ADR 0006), ``memory-eligibility-policy/1``.

``memory-eligibility/1`` (no policy file; confirmations only) remains the
default. ``memory-eligibility/2+sim-supervised``
(``config/memory_eligibility_sim_supervised.yaml``) additionally lets a
past trial **without** confirmed evidence count by its valid offline
supervisory label. The policy pins the selection configuration it
applies to by version and SHA-256 (``check``): its gates, k, band,
medoid selection and fallback are not changed by the policy.

``memory-eligibility/3+evidence-quality``
(``config/memory_eligibility_evidence_quality.yaml``, schema
``memory-eligibility-policy/2``, 06B C02) keeps everything of policy 2 and
adds the evidence-quality rule (``evidence_quality``): a success may
support only if its effort sweep is complete in the pinned index. A
schema 2 policy may pin more than one selection configuration (each by
version and SHA-256) and may have the status ``development``: it is then
used in development experiments only, never in a frozen evaluation.

``memory-eligibility/4+evidence-quality+hold`` (06B step 3,
``config/memory_eligibility_hold.yaml``, schema 2) keeps policy 3 with
the evidence-quality index of rule ``evidence-quality/2`` (a level not
executed at its target holding effort does not count) and adds the
holding-effort evidence index (``hold_evidence``, rule
``hold-evidence-quality/1``) that the holding-effort decision
(``hold``) reads. Development status only.
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
from pathlib import Path

from grasping_control.memory.evidence_quality import (
    EvidenceQualityIndex,
    load_evidence_quality,
)
from grasping_control.memory.evidence_quality import (
    RULE as QUALITY_RULE,
)
from grasping_control.memory.evidence_quality import RULE_2 as QUALITY_RULE_2
from grasping_control.memory.hold_evidence import HoldEvidenceIndex, load_hold_evidence
from grasping_control.memory.hold_evidence import RULE as HOLD_RULE
from grasping_control.memory.selection_config import SelectionConfig
from grasping_control.memory.supervision import (
    CRITERION_VERSIONS,
    LABEL_SCHEMA,
    LABEL_SOURCE,
    SupervisoryLabel,
)
import yaml

SCHEMA = 'memory-eligibility-policy/1'
SCHEMA_2 = 'memory-eligibility-policy/2'
SIM_SUPERVISED_VERSION = 'memory-eligibility/2+sim-supervised'
EVIDENCE_QUALITY_VERSION = 'memory-eligibility/3+evidence-quality'
HOLD_VERSION = 'memory-eligibility/4+evidence-quality+hold'
POLICY_FILE = 'memory_eligibility_sim_supervised.yaml'
EVIDENCE_QUALITY_FILE = 'memory_eligibility_evidence_quality.yaml'
HOLD_FILE = 'memory_eligibility_hold.yaml'


class EligibilityPolicyError(ValueError):
    """A policy file that cannot be used, or one used with another selection."""


@dataclass(frozen=True)
class EligibilityPolicy:
    """Which evidence may make a past trial support or caution."""

    version: str
    status: str
    selection_version: str
    selection_sha256: str
    criterion_versions: tuple[str, ...]
    sha256: str = ''
    source: str = ''
    schema: str = SCHEMA
    # Schema 2: further pinned selection configurations and the
    # evidence-quality index (None: no evidence-quality rule).
    other_selections: tuple[tuple[str, str], ...] = ()
    quality: EvidenceQualityIndex | None = None
    # Policy 4: the holding-effort evidence index (None: no holding-effort decision).
    hold: HoldEvidenceIndex | None = None

    @property
    def selections(self) -> tuple[tuple[str, str], ...]:
        """Return every (version, SHA-256) of a selection configuration the policy pins."""
        return ((self.selection_version, self.selection_sha256), *self.other_selections)

    def accepts(self, label: SupervisoryLabel | None) -> bool:
        """Return whether ``label`` may stand for a trial's outcome under this policy."""
        return (
            label is not None
            and label.usable
            and label.schema == LABEL_SCHEMA
            and label.label_source == LABEL_SOURCE
            and not label.hardware_observation
            and label.criterion_version in self.criterion_versions
        )

    def check(self, selection: SelectionConfig) -> None:
        """Raise unless ``selection`` is the configuration the policy pins."""
        if (selection.version, selection.sha256) not in self.selections:
            pinned = ', '.join(f'{v} ({h[:12]})' for v, h in self.selections)
            raise EligibilityPolicyError(
                f'{self.version} applies to selection {pinned}, not {selection.version} '
                f'({selection.sha256[:12]})'
            )

    def identity(self) -> dict[str, str]:
        """Return what a decision records about the policy."""
        identity = {
            'schema': self.schema,
            'version': self.version,
            'status': self.status,
            'sha256': self.sha256,
        }
        if self.quality is not None:
            identity['evidence_quality_rule'] = self.quality.rule
            identity['evidence_quality_sha256'] = self.quality.sha256
        if self.hold is not None:
            identity['hold_evidence_rule'] = self.hold.rule
            identity['hold_evidence_sha256'] = self.hold.sha256
        return identity


def default_path(name: str = POLICY_FILE) -> Path:
    """Return an installed policy file (the source tree's when not installed)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory('grasping_control')) / 'config' / name
    except (ImportError, LookupError):
        return Path(__file__).resolve().parents[2] / 'config' / name


def load_eligibility_policy(path: Path | None = None) -> EligibilityPolicy:
    """Load and check a policy file (default: the simulation-supervised one)."""
    path = path or default_path()
    raw = path.read_bytes()
    data = yaml.safe_load(raw)
    if isinstance(data, dict) and data.get('schema') == SCHEMA_2:
        return _load_schema_2(path, raw, data)
    if not isinstance(data, dict) or data.get('schema') != SCHEMA:
        raise EligibilityPolicyError(f'{path}: schema must be {SCHEMA} or {SCHEMA_2}')
    if set(data) != {'schema', 'version', 'status', 'selection', 'evidence'}:
        raise EligibilityPolicyError(f'{path}: unexpected or missing fields')
    if data['version'] != SIM_SUPERVISED_VERSION:
        raise EligibilityPolicyError(f'{path}: unknown policy {data["version"]!r}')
    if data['status'] != 'frozen':
        raise EligibilityPolicyError(f'{path}: a policy is used only when frozen')
    selection, evidence = data['selection'], data['evidence']
    if not isinstance(selection, dict) or not isinstance(evidence, dict):
        raise EligibilityPolicyError(f'{path}: selection and evidence are mappings')
    supervised = evidence.get('simulation_supervised')
    if evidence.get('confirmed') is not True or not isinstance(supervised, dict):
        raise EligibilityPolicyError(
            f'{path}: confirmed evidence stays admissible; supervision is described'
        )
    criteria = _criteria(path, supervised)
    return EligibilityPolicy(
        version=str(data['version']),
        status=str(data['status']),
        selection_version=str(selection['version']),
        selection_sha256=str(selection['sha256']),
        criterion_versions=criteria,
        sha256=hashlib.sha256(raw).hexdigest(),
        source=str(path),
    )


def _criteria(path: Path, supervised: dict[str, object]) -> tuple[str, ...]:
    versions = supervised.get('criterion_versions', ())
    if not isinstance(versions, (list, tuple)):
        raise EligibilityPolicyError(f'{path}: criterion_versions is a list')
    criteria = tuple(str(c) for c in versions)
    if (
        supervised.get('label_schema') != LABEL_SCHEMA
        or supervised.get('label_source') != LABEL_SOURCE
        or not criteria
        or not set(criteria) <= set(CRITERION_VERSIONS)
    ):
        raise EligibilityPolicyError(
            f'{path}: supervision is {LABEL_SCHEMA} from {LABEL_SOURCE} under criterion v2'
        )
    return criteria


def _load_schema_2(path: Path, raw: bytes, data: dict[str, object]) -> EligibilityPolicy:
    """Load a ``memory-eligibility-policy/2`` file (the evidence-quality policy)."""
    if set(data) != {'schema', 'version', 'status', 'selections', 'evidence'}:
        raise EligibilityPolicyError(f'{path}: unexpected or missing fields')
    version = data['version']
    if version not in (EVIDENCE_QUALITY_VERSION, HOLD_VERSION):
        raise EligibilityPolicyError(f'{path}: unknown policy {version!r}')
    keys = {'confirmed', 'simulation_supervised', 'quality'}
    if version == HOLD_VERSION:
        keys.add('hold')
    rule = QUALITY_RULE if version == EVIDENCE_QUALITY_VERSION else QUALITY_RULE_2
    if data['status'] not in ('development', 'frozen'):
        raise EligibilityPolicyError(f'{path}: status is development or frozen')
    selections, evidence = data['selections'], data['evidence']
    if (
        not isinstance(selections, list)
        or not selections
        or not all(isinstance(s, dict) and {'version', 'sha256'} <= set(s) for s in selections)
    ):
        raise EligibilityPolicyError(f'{path}: selections lists pinned versions and digests')
    pins = tuple((str(s['version']), str(s['sha256'])) for s in selections)
    if len(set(pins)) != len(pins):
        raise EligibilityPolicyError(f'{path}: a selection is pinned twice')
    if not isinstance(evidence, dict) or set(evidence) != keys:
        raise EligibilityPolicyError(f'{path}: evidence states exactly {sorted(keys)}')
    supervised, quality = evidence['simulation_supervised'], evidence['quality']
    if evidence['confirmed'] is not True or not isinstance(supervised, dict):
        raise EligibilityPolicyError(
            f'{path}: confirmed evidence stays admissible; supervision is described'
        )
    if (
        not isinstance(quality, dict)
        or quality.get('rule') != rule
        or not isinstance(quality.get('index'), str)
        or not isinstance(quality.get('sha256'), str)
    ):
        raise EligibilityPolicyError(f'{path}: quality names the {rule} index and digest')
    try:
        index = load_evidence_quality(path.parent / quality['index'], quality['sha256'])
    except (OSError, ValueError) as error:
        raise EligibilityPolicyError(f'{path}: evidence-quality index: {error}') from error
    if index.rule != rule:
        raise EligibilityPolicyError(f'{path}: the index is {index.rule}, not {rule}')
    hold = None
    if version == HOLD_VERSION:
        entry = evidence['hold']
        if (
            not isinstance(entry, dict)
            or set(entry) != {'rule', 'index', 'sha256'}
            or entry['rule'] != HOLD_RULE
            or not isinstance(entry['index'], str)
            or not isinstance(entry['sha256'], str)
        ):
            raise EligibilityPolicyError(f'{path}: hold names the {HOLD_RULE} index and digest')
        try:
            hold = load_hold_evidence(path.parent / entry['index'], entry['sha256'])
        except (OSError, ValueError, KeyError, TypeError) as error:
            raise EligibilityPolicyError(f'{path}: hold evidence index: {error}') from error
    return EligibilityPolicy(
        version=str(data['version']),
        status=str(data['status']),
        selection_version=pins[0][0],
        selection_sha256=pins[0][1],
        criterion_versions=_criteria(path, supervised),
        sha256=hashlib.sha256(raw).hexdigest(),
        source=str(path),
        schema=SCHEMA_2,
        other_selections=pins[1:],
        quality=index,
        hold=hold,
    )

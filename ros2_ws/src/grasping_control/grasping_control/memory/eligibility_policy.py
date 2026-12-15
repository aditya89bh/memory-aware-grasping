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
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
from pathlib import Path

from grasping_control.memory.selection_config import SelectionConfig
from grasping_control.memory.supervision import (
    CRITERION_VERSIONS,
    LABEL_SCHEMA,
    LABEL_SOURCE,
    SupervisoryLabel,
)
import yaml

SCHEMA = 'memory-eligibility-policy/1'
SIM_SUPERVISED_VERSION = 'memory-eligibility/2+sim-supervised'
POLICY_FILE = 'memory_eligibility_sim_supervised.yaml'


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
        if (selection.version, selection.sha256) != (
            self.selection_version,
            self.selection_sha256,
        ):
            raise EligibilityPolicyError(
                f'{self.version} applies to selection {self.selection_version} '
                f'({self.selection_sha256[:12]}), not {selection.version} '
                f'({selection.sha256[:12]})'
            )

    def identity(self) -> dict[str, str]:
        """Return what a decision records about the policy."""
        return {
            'schema': self.schema,
            'version': self.version,
            'status': self.status,
            'sha256': self.sha256,
        }


def default_path() -> Path:
    """Return the installed policy file (the source tree's when not installed)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory('grasping_control')) / 'config' / POLICY_FILE
    except (ImportError, LookupError):
        return Path(__file__).resolve().parents[2] / 'config' / POLICY_FILE


def load_eligibility_policy(path: Path | None = None) -> EligibilityPolicy:
    """Load and check a policy file (default: the simulation-supervised one)."""
    path = path or default_path()
    raw = path.read_bytes()
    data = yaml.safe_load(raw)
    if not isinstance(data, dict) or data.get('schema') != SCHEMA:
        raise EligibilityPolicyError(f'{path}: schema must be {SCHEMA}')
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
    criteria = tuple(str(c) for c in supervised.get('criterion_versions', ()))
    if (
        supervised.get('label_schema') != LABEL_SCHEMA
        or supervised.get('label_source') != LABEL_SOURCE
        or not criteria
        or not set(criteria) <= set(CRITERION_VERSIONS)
    ):
        raise EligibilityPolicyError(
            f'{path}: supervision is {LABEL_SCHEMA} from {LABEL_SOURCE} under criterion v2'
        )
    return EligibilityPolicy(
        version=str(data['version']),
        status=str(data['status']),
        selection_version=str(selection['version']),
        selection_sha256=str(selection['sha256']),
        criterion_versions=criteria,
        sha256=hashlib.sha256(raw).hexdigest(),
        source=str(path),
    )

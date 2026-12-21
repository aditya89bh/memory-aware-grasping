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
The experience-history collection grid (05B C10), ``experience-collection-config/1``.

Loaded from ``config/experience_collection.yaml`` (see its header). The
collection runs the frozen adaptive controller with exactly one parameter
changed per trial, the initial (contact) effort, in the gripper's native
unit and quantity; this module checks that, plans the trial order and
builds each trial's configuration:

- ``check`` compares the grid with the frozen adaptive configuration (its
  version, SHA-256, effort unit, quantity, baseline and effort range) and
  with the memory's approved initial-effort band; any difference is a
  problem, and a collection with a problem must not run;
- ``plan`` orders the trials: scenarios in the order given (the scenario
  file's), and within each scenario every grid value once, in an order
  shuffled with ``order_seed`` and the scenario id;
- ``with_initial_effort`` returns the adaptive configuration with only the
  gripper's contact effort replaced.

Declaring the grid does not approve the collection: the configuration's
``status`` stays ``declared`` until the project owner approves running it.

Two modes share the schema (05E C06, ADR 0006):

- ``autonomous-confirmation`` (the default; ``experience_collection.yaml``):
  outcomes were to come from an authorised confirmation source; declared,
  blocked;
- ``simulation-supervised`` (``experience_collection_sim_supervised.yaml``):
  outcomes come from the offline labelling process; the configuration must
  name it in a ``supervision`` section (process, label schema and source,
  criterion v2), and an approved one must name its
  approval. The grid, scenarios and order rules are the same.

``experience-collection-config/2`` (06B, the holding-effort factorial)
varies the initial **and** the holding effort. Each gripper declares the
frozen holding effort (``hold_baseline``) and factorial ``cells``: a stage
name, optionally the loads it applies to, and the initial and holding
efforts it crosses. ``plan`` runs, per scenario, every (initial, hold)
combination of the cells that apply to its load, each once, in the seeded
order; ``with_efforts`` replaces both efforts. Schema 2 is
simulation-supervised only; initial efforts stay inside the memory's band
and both efforts inside the frozen effort range.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
import hashlib
import math
from pathlib import Path
import random

from grasping_control.application.adaptive_config import AdaptiveConfig
import yaml

SCHEMA = 'experience-collection-config/1'
STATUSES = ('declared', 'approved')
CONFIG_FILE = 'experience_collection.yaml'
SIM_SUPERVISED_FILE = 'experience_collection_sim_supervised.yaml'
AUTONOMOUS, SIM_SUPERVISED = 'autonomous-confirmation', 'simulation-supervised'
MODES = (AUTONOMOUS, SIM_SUPERVISED)
# What a simulation-supervised collection's supervision must be (ADR 0006).
SUPERVISION = {
    'process': 'offline-supervision/1',
    'label_schema': 'offline-supervisory-label/1',
    'label_source': 'offline-mujoco-evaluator',
    'criterion_version': 'evaluator-retention/2',
}
VARIED = 'initial_effort'
SCHEMA_2 = 'experience-collection-config/2'
HOLD_FACTORIAL_FILE = 'experience_collection_hold_factorial.yaml'
VARIED_2 = ('initial_effort', 'hold_effort')


class CollectionError(ValueError):
    """A collection configuration that cannot be used."""


@dataclass(frozen=True)
class FactorialCell:
    """One stage of a factorial grid (schema 2): efforts crossed on some loads."""

    stage: str
    loads: tuple[str, ...] | None  # None: every load
    initial_efforts: tuple[float, ...]
    hold_efforts: tuple[float, ...]

    def applies(self, scenario_id: str) -> bool:
        """Return whether the cell applies to a scenario (its id ends in the load)."""
        return self.loads is None or scenario_id.rsplit('/', 1)[-1] in self.loads

    def to_record(self) -> dict[str, object]:
        """Return the JSON-compatible record of the cell."""
        return {
            'stage': self.stage,
            'loads': None if self.loads is None else list(self.loads),
            'initial_efforts': list(self.initial_efforts),
            'hold_efforts': list(self.hold_efforts),
        }


@dataclass(frozen=True)
class GripperGrid:
    """One gripper's effort grid, in its native unit."""

    gripper: str
    unit: str
    quantity: str
    baseline: float
    initial_efforts: tuple[float, ...]  # schema 2: every initial effort of the cells
    hold_baseline: float | None = None  # schema 2 only
    cells: tuple[FactorialCell, ...] = ()  # schema 2 only


@dataclass(frozen=True)
class CollectionConfig:
    """The declared collection: policy, scenarios, order and grids."""

    version: str
    status: str
    configuration: str
    configuration_version: str
    configuration_sha256: str
    scenario_set: str
    split: str
    repetitions: tuple[int, ...]
    order_seed: int
    grippers: Mapping[str, GripperGrid]
    expected_trials: int
    sha256: str = ''
    source: str = ''
    schema: str = SCHEMA
    mode: str = AUTONOMOUS
    supervision: Mapping[str, str] | None = None
    approval: Mapping[str, str] | None = None

    def to_record(self) -> dict[str, object]:
        """Return the JSON-compatible provenance record."""
        return {
            'schema': self.schema,
            'version': self.version,
            'status': self.status,
            'sha256': self.sha256,
            'configuration': self.configuration,
            'configuration_version': self.configuration_version,
            'configuration_sha256': self.configuration_sha256,
            'scenario_set': self.scenario_set,
            'split': self.split,
            'repetitions': list(self.repetitions),
            'order_seed': self.order_seed,
            'grippers': {
                name: {
                    'unit': grid.unit,
                    'quantity': grid.quantity,
                    'baseline': grid.baseline,
                    'initial_efforts': list(grid.initial_efforts),
                    **(
                        {
                            'hold_baseline': grid.hold_baseline,
                            'cells': [c.to_record() for c in grid.cells],
                        }
                        if grid.cells
                        else {}
                    ),
                }
                for name, grid in self.grippers.items()
            },
            'expected_trials': self.expected_trials,
            **(
                {
                    'mode': self.mode,
                    'supervision': dict(self.supervision or {}),
                    'approval': dict(self.approval or {}),
                }
                if self.mode != AUTONOMOUS
                else {}
            ),
        }


@dataclass(frozen=True)
class CollectionTrial:
    """One planned collection trial."""

    index: int
    gripper: str
    scenario_id: str
    initial_effort: float
    hold_effort: float | None = None  # schema 2: the planned holding effort

    @property
    def trial_key(self) -> str:
        """Return a key unique within the collection (scenario and efforts)."""
        key = f'{self.scenario_id}/effort_{self.initial_effort:g}'
        return key if self.hold_effort is None else f'{key}/hold_{self.hold_effort:g}'


def default_path(name: str = CONFIG_FILE) -> Path:
    """Return an installed configuration file (the source tree's when not installed)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory('grasping_control')) / 'config' / name
    except (ImportError, LookupError):
        return Path(__file__).resolve().parents[2] / 'config' / name


def load_collection_config(path: Path | None = None) -> CollectionConfig:
    """Load and validate the collection configuration (structure only; see ``check``)."""
    path = path or default_path()
    raw = path.read_bytes()
    data = yaml.safe_load(raw)
    if not isinstance(data, dict) or data.get('schema') not in (SCHEMA, SCHEMA_2):
        raise CollectionError(f'{path}: schema must be {SCHEMA} or {SCHEMA_2}')
    factorial = data['schema'] == SCHEMA_2
    if data.get('status') not in STATUSES:
        raise CollectionError(f'{path}: status must be one of {STATUSES}')
    policy, scenarios, order = data.get('policy'), data.get('scenarios'), data.get('order')
    if not all(isinstance(part, dict) for part in (policy, scenarios, order)):
        raise CollectionError(f'{path}: policy, scenarios and order are required')
    assert isinstance(policy, dict) and isinstance(scenarios, dict) and isinstance(order, dict)
    varied = policy.get('varied')
    if factorial:
        if policy.get('controller') != 'adaptive' or tuple(varied or ()) != VARIED_2:
            raise CollectionError(f'a {SCHEMA_2} collection varies the adaptive {VARIED_2}')
        if data.get('mode') != SIM_SUPERVISED:
            raise CollectionError(f'a {SCHEMA_2} collection is {SIM_SUPERVISED}')
    elif policy.get('controller') != 'adaptive' or varied != VARIED:
        raise CollectionError('the collection varies only the adaptive initial_effort')
    if scenarios.get('split') != 'development':
        raise CollectionError('the history comes from the development split only')
    mode = str(data.get('mode', AUTONOMOUS))
    if mode not in MODES:
        raise CollectionError(f'{path}: mode must be one of {MODES}')
    supervision = data.get('supervision')
    approval = data.get('approval')
    if mode == AUTONOMOUS and supervision is not None:
        raise CollectionError('an autonomous-confirmation collection has no supervision')
    if mode == SIM_SUPERVISED:
        if (
            not isinstance(supervision, dict)
            or {str(k): str(v) for k, v in supervision.items()} != SUPERVISION
        ):
            raise CollectionError(
                f'a simulation-supervised collection is supervised by {SUPERVISION}'
            )
        if data['status'] == 'approved' and not (
            isinstance(approval, dict) and approval.get('reference')
        ):
            raise CollectionError(
                'an approved simulation-supervised collection names its approval'
            )
    repetitions = tuple(int(r) for r in scenarios.get('repetitions', ()))
    if not repetitions:
        raise CollectionError('scenarios.repetitions is required')
    grids: dict[str, GripperGrid] = {}
    grippers = data.get('grippers')
    if not isinstance(grippers, dict) or not grippers:
        raise CollectionError('grippers is required')
    for name, entry in grippers.items():
        if not isinstance(entry, dict):
            raise CollectionError(f'{name}: expected a mapping')
        if factorial:
            grids[str(name)] = _factorial_grid(str(name), entry)
            continue
        efforts = tuple(float(v) for v in entry.get('initial_efforts', ()))
        baseline = float(entry['baseline'])
        if len(efforts) < 2 or list(efforts) != sorted(set(efforts)):
            raise CollectionError(f'{name}: initial_efforts must be distinct and increasing')
        if not all(math.isfinite(v) and v > 0 for v in (*efforts, baseline)):
            raise CollectionError(f'{name}: efforts must be finite and positive')
        if baseline not in efforts:
            raise CollectionError(f'{name}: the grid must include the baseline {baseline:g}')
        grids[str(name)] = GripperGrid(
            str(name), str(entry['unit']), str(entry['quantity']), baseline, efforts
        )
    return CollectionConfig(
        schema=str(data['schema']),
        version=str(data['version']),
        status=str(data['status']),
        configuration=str(policy['configuration']),
        configuration_version=str(policy['configuration_version']),
        configuration_sha256=str(policy['configuration_sha256']),
        scenario_set=str(scenarios['set']),
        split=str(scenarios['split']),
        repetitions=repetitions,
        order_seed=int(order['seed']),
        grippers=grids,
        expected_trials=int(data['expected_trials']),
        sha256=hashlib.sha256(raw).hexdigest(),
        source=str(path),
        mode=mode,
        supervision=None
        if supervision is None
        else {str(k): str(v) for k, v in supervision.items()},
        approval=None if approval is None else {str(k): str(v) for k, v in approval.items()},
    )


def _efforts(name: str, values: object, what: str) -> tuple[float, ...]:
    efforts = tuple(float(v) for v in values) if isinstance(values, list) else ()
    if not efforts or list(efforts) != sorted(set(efforts)):
        raise CollectionError(f'{name}: {what} must be distinct and increasing')
    if not all(math.isfinite(v) and v > 0 for v in efforts):
        raise CollectionError(f'{name}: efforts must be finite and positive')
    return efforts


def _factorial_grid(name: str, entry: Mapping[str, object]) -> GripperGrid:
    cells = []
    raw_cells = entry.get('cells')
    if not isinstance(raw_cells, list) or not raw_cells:
        raise CollectionError(f'{name}: cells is required')
    for raw in raw_cells:
        if not isinstance(raw, dict) or not raw.get('stage'):
            raise CollectionError(f'{name}: every cell names its stage')
        loads = raw.get('loads')
        if loads is not None and (not isinstance(loads, list) or not loads):
            raise CollectionError(f'{name}: cell loads must be a non-empty list')
        cells.append(
            FactorialCell(
                str(raw['stage']),
                None if loads is None else tuple(str(v) for v in loads),
                _efforts(name, raw.get('initial_efforts'), 'initial_efforts'),
                _efforts(name, raw.get('hold_efforts'), 'hold_efforts'),
            )
        )
    if len({c.stage for c in cells}) != len(cells):
        raise CollectionError(f'{name}: stage names must be distinct')
    baseline, hold = float(str(entry['baseline'])), float(str(entry['hold_baseline']))
    initial = tuple(sorted({v for c in cells for v in c.initial_efforts}))
    return GripperGrid(
        name, str(entry['unit']), str(entry['quantity']), baseline, initial, hold, tuple(cells)
    )


def check(
    config: CollectionConfig, adaptive: AdaptiveConfig, band: float, backend: str = 'trajectory'
) -> list[str]:
    """
    Return every way the grid departs from the frozen policy or the memory band.

    ``band`` is the memory's approved initial-effort band (a fraction of the
    baseline, memory_selection.yaml). Empty means the grid can be used.
    """
    problems = []
    if adaptive.status != 'frozen':
        problems.append(f'the adaptive configuration is {adaptive.status!r}, not frozen')
    if adaptive.version != config.configuration_version:
        problems.append(
            f'adaptive configuration {adaptive.version} is not {config.configuration_version}'
        )
    if adaptive.sha256 != config.configuration_sha256:
        problems.append('the adaptive configuration file differs from the declared SHA-256')
    for name, grid in config.grippers.items():
        try:
            frozen = adaptive.parameters(name, backend)
        except KeyError:
            problems.append(f'{name}: no adaptive controller for backend {backend}')
            continue
        effort = frozen.contact_effort
        if (grid.unit, grid.quantity) != (effort.unit, effort.quantity):
            problems.append(
                f'{name}: grid in {grid.quantity} [{grid.unit}], the controller uses '
                f'{effort.quantity} [{effort.unit}]'
            )
        if not math.isclose(grid.baseline, effort.value):
            problems.append(f'{name}: baseline {grid.baseline:g} is not {effort.value:g}')
        for value in grid.initial_efforts:
            if not frozen.effort_min <= value <= frozen.effort_max:
                problems.append(
                    f'{name}: {value:g} outside the effort range '
                    f'[{frozen.effort_min:g}, {frozen.effort_max:g}]'
                )
            if abs(value - effort.value) > band * effort.value + 1e-9:
                problems.append(f'{name}: {value:g} outside the +/-{band:.0%} band')
        if grid.cells:
            hold = frozen.hold_effort
            if grid.hold_baseline is None or not math.isclose(grid.hold_baseline, hold.value):
                problems.append(
                    f'{name}: hold baseline {grid.hold_baseline} is not {hold.value:g}'
                )
            for value in sorted({v for c in grid.cells for v in c.hold_efforts}):
                if not frozen.effort_min <= value <= frozen.effort_max:
                    problems.append(
                        f'{name}: hold {value:g} outside the effort range '
                        f'[{frozen.effort_min:g}, {frozen.effort_max:g}]'
                    )
    return problems


def grid_order(config: CollectionConfig, gripper: str, scenario_id: str) -> tuple[float, ...]:
    """Return the grid values of one scenario in their seeded order."""
    values = list(config.grippers[gripper].initial_efforts)
    random.Random(f'{config.order_seed}:{scenario_id}').shuffle(values)
    return tuple(values)


def factorial_order(
    config: CollectionConfig, gripper: str, scenario_id: str
) -> tuple[tuple[float, float], ...]:
    """Return the (initial, hold) combinations of one scenario in their seeded order."""
    combinations: list[tuple[float, float]] = []
    for cell in config.grippers[gripper].cells:
        if cell.applies(scenario_id):
            for initial in cell.initial_efforts:
                for hold in cell.hold_efforts:
                    if (initial, hold) not in combinations:
                        combinations.append((initial, hold))
    random.Random(f'{config.order_seed}:{scenario_id}').shuffle(combinations)
    return tuple(combinations)


def plan(
    config: CollectionConfig, scenarios: Mapping[str, Sequence[str]]
) -> list[CollectionTrial]:
    """
    Return the collection's trials in order.

    ``scenarios`` maps each gripper to its scenario ids in scenario-file
    order (development split, the declared repetitions; the caller selects
    them). Grippers run in the configuration's order.
    """
    trials: list[CollectionTrial] = []
    for gripper in config.grippers:
        for scenario_id in scenarios.get(gripper, ()):
            if config.grippers[gripper].cells:
                for initial, hold in factorial_order(config, gripper, scenario_id):
                    trials.append(
                        CollectionTrial(len(trials), gripper, scenario_id, initial, hold)
                    )
                continue
            for effort in grid_order(config, gripper, scenario_id):
                trials.append(CollectionTrial(len(trials), gripper, scenario_id, effort))
    return trials


def with_initial_effort(
    adaptive: AdaptiveConfig, gripper: str, effort: float, backend: str = 'trajectory'
) -> AdaptiveConfig:
    """Return ``adaptive`` with only the gripper's initial (contact) effort replaced."""
    frozen = adaptive.parameters(gripper, backend)
    if not frozen.effort_min <= effort <= frozen.effort_max:
        raise CollectionError(
            f'{effort:g} outside the effort range [{frozen.effort_min:g}, {frozen.effort_max:g}]'
        )
    parameters = replace(frozen, contact_effort=replace(frozen.contact_effort, value=effort))
    return replace(adaptive, controllers={**adaptive.controllers, (gripper, backend): parameters})


def with_efforts(
    adaptive: AdaptiveConfig,
    gripper: str,
    initial: float,
    hold: float,
    backend: str = 'trajectory',
) -> AdaptiveConfig:
    """Return ``adaptive`` with only the gripper's initial and holding efforts replaced."""
    frozen = with_initial_effort(adaptive, gripper, initial, backend).parameters(gripper, backend)
    if not frozen.effort_min <= hold <= frozen.effort_max:
        raise CollectionError(
            f'hold {hold:g} outside the effort range '
            f'[{frozen.effort_min:g}, {frozen.effort_max:g}]'
        )
    parameters = replace(frozen, hold_effort=replace(frozen.hold_effort, value=hold))
    return replace(adaptive, controllers={**adaptive.controllers, (gripper, backend): parameters})

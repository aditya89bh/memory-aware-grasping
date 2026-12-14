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
Conversion of application trial records into experiences (C27).

Input: one trial record as grasping_control.application.recording writes
it (``conventional-grasp-record/2`` or ``/3``; the conventional or the
adaptive policy). Output: an ``Experience``. A ``/3`` record carries the
task's structured declarations (05A C01, C02): the object and environment
attributes the task declared (including the expected external load) are
kept with their source, unit and note; a ``/2`` record has none, so they
stay unavailable. The experience's execution times are the record's wall
clock start and finish; its target holding effort is the adaptive policy's
recorded hold effort (the conventional grasp holds at its grasp effort).

Only the application's own data is read, field by field: the task's
declarations, the commands as requested and answered, the observations,
the policy record, the outcome classification and the provenance. The
following never enter an experience:

- evaluator and simulator data: the record does not contain any; a record
  whose evidence names the evaluator as a source is refused
  (PrivilegedDataError), and the evaluator's files (evaluation_v2.jsonl,
  load.jsonl) are never read;
- the readable trial id and command ids: a harness may name trials after
  evaluation scenarios (object, load), so the experience keeps an opaque
  ``trial_ref`` (a hash of the trial id and its start stamps); the source
  record and its hash
  keep the traceability;
- free text the task attached (``notes``) and the run's harness metadata
  (benchmark names, scenario file hashes).

Unknown values stay unavailable; the outcome label is copied, never
strengthened (``evidence``).
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import hashlib
import statistics

from grasping_control.application.declarations import (
    DeclarationError,
    EnvironmentDeclaration,
    NOT_DECLARED,
    ObjectDeclaration,
)
from grasping_control.memory.context import (
    ContextModel,
    ContextSource,
    ContextValue,
    environment_context,
    object_context,
    unavailable,
)
from grasping_control.memory.evidence import (
    EvidenceItem,
    MeasurementValidity,
    OutcomeEvidence,
    OutcomeLabel,
    reliability_of,
)
from grasping_control.memory.experience import (
    AdaptiveAction,
    canonical_json,
    CommandStatus,
    ExecutionSummary,
    Experience,
    ExperienceError,
    HardwareConfig,
    ObservationSummary,
    ParameterSelection,
    ParameterSet,
    Provenance,
    SCHEMA_VERSION,
)

CONVERTER = 'trial-record-to-experience/2'
SOURCE_SCHEMAS = ('conventional-grasp-record/2', 'conventional-grasp-record/3')
# Declared attributes an experience keeps (object-declaration/1,
# environment-declaration/1 -> context), by the same names.
DECLARED_OBJECT = (
    'shape',
    'width_m',
    'depth_m',
    'height_m',
    'grip_width_m',
    'mass_kg',
    'material',
    'friction',
)
DECLARED_ENVIRONMENT = (
    'support',
    'orientation',
    'expected_load_n',
    'expected_load_direction',
    'expected_load_duration_s',
    'measured_load_n',
)
SELECTION = {'conventional': 'frozen_profile', 'adaptive': 'adaptive_frozen'}
# Policies whose execution record is the adaptive controller's: the
# memory-aware record wraps the adaptive one unchanged (05A C19) and states
# its own parameter selection.
ADAPTIVE_KINDS = ('adaptive', 'memory_aware')
USABLE = ('measured', 'estimated')
NOT_MEASURED = 'not measured by the application'


class ConversionError(ExperienceError):
    """A trial record cannot be converted into an experience."""


class PrivilegedDataError(ConversionError):
    """A trial record carries evaluator or simulator data."""


def trial_ref(trial_id: str, started_wall: float, started_monotonic: float) -> str:
    """
    Return the opaque reference of one execution of an application trial.

    A trial id names a task (two policies may run the same one); with its
    start stamps the reference names one execution.
    """
    key = f'{trial_id}|{started_wall!r}|{started_monotonic!r}'
    return 'trial-' + hashlib.sha256(key.encode('utf-8')).hexdigest()[:24]


def source_sha256(record: Mapping[str, object]) -> str:
    """Return the SHA-256 of a trial record's canonical JSON."""
    return hashlib.sha256(canonical_json(record).encode('utf-8')).hexdigest()


def convert(
    record: Mapping[str, object],
    environment: Mapping[str, ContextValue] | None = None,
) -> Experience:
    """
    Return the experience of the application trial ``record``.

    ``environment`` holds what the deployment declares about the
    environment (for example ``execution``: declared 'simulation'); every
    attribute not given is unavailable. Raise ConversionError for a
    record that cannot be converted and PrivilegedDataError for one
    carrying evaluator data.
    """
    try:
        return _convert(record, environment or {})
    except ConversionError:
        raise
    except ExperienceError as error:
        raise ConversionError(str(error)) from error
    except (KeyError, TypeError, ValueError, AttributeError) as error:
        raise ConversionError(f'malformed trial record: {error!r}') from error


def _convert(record: Mapping[str, object], environment: Mapping[str, ContextValue]) -> Experience:
    schema = record.get('schema')
    if schema not in SOURCE_SCHEMAS:
        raise ConversionError(f'trial record schema {schema!r} is not one of {SOURCE_SCHEMAS}')
    evidence = [_evidence_item(e) for e in _list(record['evidence'])]
    policy = _map(record['policy'])
    kind = str(policy['kind'])
    commands = [_map(c) for c in _list(record['commands'])]
    outcome_record = record.get('outcome')
    digest = source_sha256(record)
    hardware, initial, final = _parameters(record, policy, commands)
    observations, validity, contact_aperture = _observations(record, policy)
    termination = policy.get('termination')
    indications = ('potential_loss',) if observations.loss_indicated else ()
    if outcome_record is None:
        outcome = OutcomeEvidence(
            OutcomeLabel.UNKNOWN,
            reliability_of(evidence),
            'the trial ended without an outcome classification',
            'none',
            tuple(evidence),
            indications,
        )
    else:
        outcome_map = _map(outcome_record)
        outcome = OutcomeEvidence(
            OutcomeLabel(outcome_map['label']),
            reliability_of(evidence),
            str(outcome_map['reason']),
            str(outcome_map['rule_version']),
            tuple(evidence),
            indications,
        )
    objects = object_context(
        category=_category(_map(record['task_context'])),
        contact_aperture_m=contact_aperture,
        **_declared_object(record),
    )
    started = _map(record['started'])
    finished = _map(record['finished'])
    return Experience(
        experience_id='exp-' + hashlib.sha256(f'{digest}/{CONVERTER}'.encode()).hexdigest()[:32],
        trial_ref=trial_ref(
            str(record['trial_id']),
            float(str(started['wall'])),
            float(str(started['monotonic'])),
        ),
        recorded_at=float(str(started['wall'])),
        hardware=hardware,
        object_context=objects,
        environment_context=_environment(environment, _declared_environment(record)),
        initial_parameters=initial,
        observations=observations,
        adaptive_actions=_actions(policy) if kind in ADAPTIVE_KINDS else (),
        final_parameters=final,
        parameter_selection=_selection(policy, kind),
        execution=ExecutionSummary(
            policy=kind,
            commands=tuple(
                CommandStatus(str(c['operation']), str(_map(c['result']).get('status')))
                for c in commands
            ),
            termination=None if termination is None else str(termination),
            final_state=None if policy.get('final_state') is None else str(policy['final_state']),
            duration_s=float(str(record['duration_s'])),
            errors=len(_list(record['errors'])),
            started_at=float(str(started['wall'])),
            finished_at=float(str(finished['wall'])),
        ),
        outcome=outcome,
        measurement_validity=validity,
        provenance=_provenance(record, kind, digest),
    )


def pre_grasp_context(
    task_context: Mapping[str, object],
    declarations: Mapping[str, object],
    environment: Mapping[str, ContextValue] | None = None,
) -> tuple[ContextModel, ContextModel]:
    """
    Return the object and environment contexts of a trial before its grasp (05A C19).

    ``task_context`` and ``declarations`` are the trial's records as the
    application writes them (``TaskContext.to_record`` and
    ``declarations``); ``environment`` is the deployment's declaration. The
    contexts are built exactly as ``convert`` builds a stored experience's,
    so a query and the experiences it is compared with agree; the in-trial
    attributes (contact aperture, measured load) are unavailable.
    """
    record = {'schema': SOURCE_SCHEMAS[-1], 'declarations': declarations}
    objects = object_context(
        category=_category(task_context),
        contact_aperture_m=unavailable('measured during the grasp'),
        **_declared_object(record),
    )
    task = {
        name: value
        for name, value in _declared_environment(record).items()
        if name not in ('measured_load_n',)  # measured during the trial
    }
    return objects, _environment(environment or {}, task)


def _category(task_context: Mapping[str, object]) -> ContextValue:
    category = task_context.get('object_category') or ''
    if not category:
        return unavailable('no category declared')
    return ContextValue(ContextSource.DECLARED, str(category), note='declared by the task')


def _declared_object(record: Mapping[str, object]) -> dict[str, ContextValue]:
    """Return the declared object attributes of a /3 record (else unavailable)."""
    values = {name: unavailable(NOT_MEASURED) for name in DECLARED_OBJECT}
    declarations = record.get('declarations')
    if record['schema'] == SOURCE_SCHEMAS[0] or not declarations:
        return values
    declared = _map(declarations).get('object')
    if declared is None:
        return values
    try:
        attributes = ObjectDeclaration.from_record(_map(declared))
    except DeclarationError as error:
        raise ConversionError(f'malformed object declaration: {error}') from error
    for name in DECLARED_OBJECT:
        value = attributes.get(name)
        values[name] = value if value.available else unavailable(value.note or NOT_DECLARED)
    return values


def _selection(policy: Mapping[str, object], kind: str) -> ParameterSelection:
    """Return where the trial's initial parameters came from."""
    recorded = policy.get('parameter_selection')
    if recorded is None:
        if kind not in SELECTION:
            raise ConversionError(f'a {kind} trial records its parameter selection')
        return ParameterSelection(SELECTION[kind])
    selection = _map(recorded)
    reference = selection.get('decision_ref')
    return ParameterSelection(
        str(selection['source']), None if reference is None else str(reference)
    )


def _declared_environment(record: Mapping[str, object]) -> dict[str, ContextValue]:
    """Return the environment attributes a /3 record's task declared."""
    declarations = record.get('declarations')
    if record['schema'] == SOURCE_SCHEMAS[0] or not declarations:
        return {}
    declared = _map(declarations).get('environment')
    if declared is None:
        return {}
    try:
        environment = EnvironmentDeclaration.from_record(_map(declared))
    except DeclarationError as error:
        raise ConversionError(f'malformed environment declaration: {error}') from error
    return {
        name: environment.get(name)
        for name in DECLARED_ENVIRONMENT
        if environment.get(name).available
    }


def _evidence_item(entry: object) -> EvidenceItem:
    item = _map(entry)
    if str(item.get('source')) == 'evaluator':
        raise PrivilegedDataError('the record holds evaluator evidence; it is never converted')
    return EvidenceItem(
        str(item['evidence_type']),
        str(item['source']),
        str(item['validity']),
        str(item.get('indication', 'none')),
    )


def _environment(
    declared: Mapping[str, ContextValue], task: Mapping[str, ContextValue]
) -> ContextModel:
    """Return the deployment's declared environment with the task's declarations."""
    for name, value in declared.items():
        if value.source is not ContextSource.DECLARED:
            raise ConversionError(f'environment {name!r} must be declared by the deployment')
    both = sorted(set(declared) & set(task))
    if both:
        raise ConversionError(f'environment {both} declared by both the deployment and the task')
    return environment_context(**declared, **task)


def _parameters(
    record: Mapping[str, object],
    policy: Mapping[str, object],
    commands: Sequence[Mapping[str, object]],
) -> tuple[HardwareConfig, ParameterSet, ParameterSet]:
    opening = None
    grasp: Mapping[str, object] | None = None
    for command in commands:
        resolved = command.get('resolved')
        if resolved is None:
            continue
        if command['operation'] == 'open' and opening is None:
            opening = float(str(_map(resolved)['aperture_m']))
        if command['operation'] == 'grasp' and grasp is None:
            grasp = _map(resolved)
    if grasp is None:
        raise ConversionError('the trial has no resolved grasp command: nothing to remember')
    effort = _map(grasp['effort'])
    speed = _map(grasp['speed'])
    provenance = _map(record['provenance'])
    hardware = HardwareConfig(
        gripper_id=str(record['gripper_id']),
        backend_id=str(record['backend_id']),
        effort_quantity=str(effort['quantity']),
        effort_unit=str(effort['unit']),
        speed_quantity=str(speed['quantity']),
        speed_unit=str(speed['unit']),
        sensing_calibration=str(provenance.get('sensing_calibration') or 'none'),
    )
    if policy['kind'] in ADAPTIVE_KINDS:
        initial = _adaptive_parameters(policy['initial_parameters'], opening, hardware)
        final = _adaptive_parameters(policy['final_parameters'], opening, hardware)
    else:
        grip = float(str(effort['value']))
        # The conventional grasp holds at its grasp effort.
        initial = final = ParameterSet(
            opening, None, None, float(str(speed['value'])), grip, hold_effort=grip
        )
    return hardware, initial, final


def _adaptive_parameters(
    entry: object, opening: float | None, hardware: HardwareConfig
) -> ParameterSet:
    values = _map(entry)
    if values.get('effort_unit') not in (None, hardware.effort_unit):
        raise ConversionError('the policy effort unit differs from the command effort unit')
    margin = values.get('approach_until_margin_m')
    effort = values.get('effort')
    hold = values.get('hold_effort')  # recorded from conventional-grasp-record/3 on
    return ParameterSet(
        opening,
        float(str(values['approach_speed'])),
        None if margin is None else float(str(margin)),
        float(str(values['contact_speed'])),
        None if effort is None else float(str(effort)),
        hold_effort=None if hold is None else float(str(hold)),
    )


def _observations(
    record: Mapping[str, object], policy: Mapping[str, object]
) -> tuple[ObservationSummary, MeasurementValidity, ContextValue]:
    snapshots = [_map(o) for o in _list(record['observations'])]
    apertures = [
        float(str(o['aperture_m']))
        for o in snapshots
        if o.get('status') in USABLE and o.get('aperture_m') is not None
    ]
    contact_aperture = (
        ContextValue(
            ContextSource.ESTIMATED,
            statistics.median(apertures),
            'm',
            'median finger aperture over the observation window after closing '
            '(free-motion calibration; not exact while the fingers touch an object)',
        )
        if apertures
        else unavailable('no usable aperture observation after closing')
    )
    window = _window_s(record)
    if policy['kind'] in ADAPTIVE_KINDS:
        series = [_map(o) for o in _list(policy['observations'])]
        decisions = [_map(d) for d in _list(policy['decisions'])]
        kinds = [str(d['kind']) for d in decisions]
        detectors = [
            str(_map(d['values']).get('detector') or '')
            for d in decisions
            if d['kind'] == 'potential_contact'
        ]
        contact = 'potential_contact' in kinds
        summary = ObservationSummary(
            samples=len(series),
            contact_detected=contact,
            contact_detector=detectors[0] if detectors else '',
            settled='settled' in kinds,
            loss_indicated='potential_loss' in kinds,
            window_s=window,
        )
        statuses = [str(o.get('status')) for o in series]
        usable = sum(
            1
            for o in series
            if o.get('status') in USABLE
            and o.get('velocity_status') not in ('gap', 'invalid_input', 'duplicate')
        )
    else:
        summary = ObservationSummary(
            samples=len(snapshots),
            contact_detected=None,
            contact_detector='',
            settled=None,
            loss_indicated=None,
            window_s=window,
        )
        statuses = [str(o.get('status')) for o in snapshots]
        usable = sum(1 for s in statuses if s in USABLE)
    validity = MeasurementValidity(
        samples=len(statuses),
        usable=usable,
        unusable=len(statuses) - usable,
        aperture_status=statuses[0] if statuses else 'missing',
        terminated_by_invalid_observations=policy.get('termination') == 'invalid_observations',
    )
    return summary, validity, contact_aperture


def _window_s(record: Mapping[str, object]) -> float | None:
    outcome = record.get('outcome')
    if outcome is None:
        return None
    window = _map(outcome).get('window')
    if window is None:
        return None
    start = _map(_map(window)['start'])
    end = _map(_map(window)['end'])
    return float(str(end['monotonic'])) - float(str(start['monotonic']))


def _actions(policy: Mapping[str, object]) -> tuple[AdaptiveAction, ...]:
    actions = []
    decisions = [_map(d) for d in _list(policy['decisions'])]
    adjustments = [_map(a) for a in _list(policy['adjustments'])]
    adjusts = [d for d in decisions if d['kind'] == 'adjust']
    for index, adjustment in enumerate(adjustments):
        decision = adjusts[index] if index < len(adjusts) else None
        code = adjustment.get('code')
        status = (
            'applied'
            if adjustment.get('applied')
            else 'deadline_expired'
            if code in (None, 'deadline_expired')
            else 'refused'
        )
        previous = adjustment.get('previous_effort')
        if previous is None and decision is not None:
            previous = _map(decision['values']).get('current')
        observation = None if decision is None else decision.get('observation')
        actions.append(
            AdaptiveAction(
                kind='effort_adjustment',
                parameter='effort',
                from_value=None if previous is None else float(str(previous)),
                to_value=float(str(adjustment['requested_effort'])),
                status=status,
                reason=str(decision['reason']) if decision is not None else str(code),
                stamp=None
                if observation is None
                else _optional_float(_map(observation).get('stamp')),
            )
        )
    for decision in decisions:
        if decision['kind'] in ('retain', 'adjustment_not_sent'):
            observation = decision.get('observation')
            effort = policy.get('final_effort')
            value = None if effort is None else float(str(effort))
            actions.append(
                AdaptiveAction(
                    kind='retain',
                    parameter='effort',
                    from_value=value,
                    to_value=value,
                    status='not_sent',
                    reason=str(decision['reason']),
                    stamp=None
                    if observation is None
                    else _optional_float(_map(observation).get('stamp')),
                )
            )
    return tuple(actions)


def _provenance(record: Mapping[str, object], kind: str, digest: str) -> Provenance:
    run = _map(record.get('run') or {})
    provenance = _map(record['provenance'])
    if kind in ADAPTIVE_KINDS:
        config = (
            provenance.get('config_schema'),
            provenance.get('config_version'),
            provenance.get('config_status'),
            provenance.get('config_sha256'),
        )
    else:
        config = (
            provenance.get('profiles_schema'),
            provenance.get('profiles_version'),
            provenance.get('profiles_status'),
            provenance.get('profiles_sha256'),
        )
    values = {
        'software_commit': run.get('git_commit'),
        'python': run.get('python'),
        'ros_distro': run.get('ros_distro'),
        'policy_config_schema': config[0],
        'policy_config_version': config[1],
        'policy_config_status': config[2],
        'policy_config_sha256': config[3],
        'classifier_rule_version': provenance.get('classifier_rule_version'),
        'source_schema': record['schema'],
        'source_sha256': digest,
        'converter': CONVERTER,
        'schema_lineage': SCHEMA_VERSION,
    }
    return Provenance({k: str(v) if v not in (None, '') else 'unknown' for k, v in values.items()})


def _optional_float(value: object) -> float | None:
    return None if value is None else float(str(value))


def _map(value: object) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise ConversionError(f'expected a mapping, got {type(value).__name__}')
    return value


def _list(value: object) -> list[object]:
    if not isinstance(value, list):
        raise ConversionError(f'expected a list, got {type(value).__name__}')
    return value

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

r"""
Operator-confirmation pilot (05B C09): recordings, blind package, ingestion.

**Development trials only; no evaluator label reaches the operator.**

``record`` runs 16 seeded development trials (8 per gripper, two per load,
first placement repetition, initial effort from the collection grid)
through the full ROS 2 and MuJoCo loop, with the EXPERIMENTAL operator
camera (``operator_view:=true``, a bench camera rendered by
mujoco_ros2_control's CameraPlugin) and the bench lasers, and writes:

- ``package/``: what the operator receives. One video per pilot trial
  (``P01.mp4`` ...), with only the pilot id, the elapsed time and the
  bench's task phase (rest, grasp, support removed, load applied, after
  load) drawn on it; a contact sheet per trial (rest / grasped / end of
  load / end of trial); ``manifest.json`` (pilot ids, gripper, load
  description, file SHA-256, frame rate, provenance); ``INSTRUCTIONS.md``;
  ``annotations_template.csv``. Pilot ids are shuffled, so the order says
  nothing about objects, efforts or outcomes.
- ``sealed/``: what the operator must not see: the pilot-id-to-trial map,
  the application records, criterion v2 evaluations, the evaluator
  trajectory summary and the bench laser verdicts. Read only by
  ``ingest`` after the annotations are complete.

``ingest`` validates a completed annotation file (``annotations.csv``,
one row per pilot trial, filled in by a person) and converts every
``success`` or ``failure`` into an ``outcome-confirmation/1`` ``operator``
confirmation for the trial's experience (``confirmations.jsonl``);
``unknown`` creates none. It then reports the operator's agreement with
criterion v2 and with the bench laser criterion, offline. It never writes
to an experience database: authorising an operator source for memory is
a separate decision.

This script never creates annotations: without a completed file, the
pilot is **awaiting annotation**.

    ROS_DOMAIN_ID=85 python benchmarks/outcome_sensing/operator_pilot.py record \
        --output results/outcome_sensing/operator_pilot
    python benchmarks/outcome_sensing/operator_pilot.py ingest \
        results/outcome_sensing/operator_pilot annotations.csv
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import csv
from dataclasses import replace
from datetime import datetime
import hashlib
import importlib.util
import json
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any
import zlib

from grasping_control.application.adaptive_config import load_adaptive_config
from grasping_control.application.policy import ADAPTIVE
from grasping_control.application.recording import run_metadata, TrialRecorder
from grasping_control.capabilities import load_capabilities
from grasping_control.memory.confirmation import (
    Authentication,
    Confirmation,
    ConfirmationKind,
    ConfirmedOutcome,
    GraspCausality,
    OutcomeCriterion,
)
from grasping_control.memory.conversion import convert
from grasping_control.memory.evidence import Reliability
from grasping_simulation.demo import encode_video, write_png
from grasping_simulation.experimental_scenarios import load_scenarios, Scenario, V2_FILE
import numpy as np
from numpy.typing import NDArray
from PIL import Image, ImageDraw
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image as ImageMessage

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
_SPEC = importlib.util.spec_from_file_location('outcome_validate', HERE / 'validate.py')
assert _SPEC is not None and _SPEC.loader is not None
validate = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = validate
_SPEC.loader.exec_module(validate)
bench = validate.bench
retention = validate.retention

PILOT = 'operator-confirmation-pilot/1'
PILOT_SEED = 5091  # fixed before any pilot trial ran
TRIALS_PER_LOAD = 2  # per gripper: 4 loads x 2 = 8 trials
CAMERA_TOPIC = '/operator_view/color'
CAMERA_RATE_HZ = 20.0  # the camera's rate in simulation time (operator_view_plugins.yaml)
RECORD_AFTER_S = 0.5  # recorded after the trial's end
OUTCOMES = ('success', 'failure', 'unknown')
COLUMNS = (
    'pilot_id',
    'annotator_id',
    'outcome',
    'observed_failure_phase',
    'confidence',
    'annotated_at_utc',
    'note',
)
PHASES = ('none', 'grasp', 'support_removed', 'load', 'after_load')
CONFIDENCE = ('high', 'medium', 'low')
CRITERION = OutcomeCriterion(
    identifier='operator_visual_retention',
    quantity='object_retention',
    description=(
        'operator watched the bench recording; success: the object stayed in the hand '
        'from support removal to the end without visible slip beyond about 5 mm; '
        'failure: it dropped, was pushed out or visibly moved further'
    ),
)
LOAD_TEXT = {
    'down_2n5': 'downward pull 2.5 N',
    'down_5n': 'downward pull 5 N',
    'down_10n': 'downward pull 10 N',
    'lateral_2n5': 'sideways push 2.5 N',
}

EXTENSION = 'operator-confirmation-pilot/1/extension'
EXTENSION_SEED = 5092  # fixed before any extension trial ran
EXTENSION_TAG = '-opx'  # scenario id suffix: extension trials never share a trial id
# Designed categories (sealed): what each trial was chosen to show, from the
# perturbations the targeted validation declared from its lasers-off design
# pilot, never from the trial's own result. Two trials per category and gripper.
CATEGORIES = ('retention', 'drop', 'displacement', 'ambiguous')
_TEXT = {
    'down': 'downward pull {} N',
    'free': 'sideways push {} N (along the open side of the hand)',
    'closing': 'push {} N toward one finger',
    'tilt': 'tilting torque {} N m with a 5 N downward pull',
    'yaw': 'twisting torque about the vertical {} N m with a 5 N downward pull',
}


def load_text(load: str) -> str:
    """Return the operator's description of a load (no outcome information)."""
    if load in LOAD_TEXT:
        return LOAD_TEXT[load]
    family, _, magnitude = load.partition('_')
    if family in _TEXT and magnitude:
        number = magnitude.removesuffix('nm').removesuffix('n').replace('p', '.')
        return _TEXT[family].format(number)
    return load


def _targeted() -> object:
    """Return the targeted validation module (its declared perturbations)."""
    name = 'outcome_sensing_targeted_validation'
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, HERE / 'targeted_validation.py')
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
    return sys.modules[name]


def extension_design(gripper: str) -> dict[str, list[str]]:
    """Return, per category, the two loads (perturbation names or 'reference')."""
    targeted: Any = _targeted()
    declared = targeted.declared_perturbations()[gripper]

    def family(name: str) -> list[Any]:
        return sorted((p for p in declared if p.family == name), key=lambda p: p.magnitude)

    return {
        'retention': ['reference', 'reference'],
        # the largest declared downward pull: chosen to remove the object
        'drop': [family('down')[-1].name, family('down')[-1].name],
        # the largest declared pushes along the free and the closing axis
        'displacement': [family('free')[-1].name, family('closing')[-1].name],
        # the smaller declared twist (the candidate below the pilot's
        # failing magnitude, or the smallest that failed): near the boundary
        'ambiguous': [family('tilt')[0].name, family('yaw')[0].name],
    }


def choose_extension(
    grippers: Sequence[str], used: dict[str, set[str]]
) -> list[tuple[str, Scenario, float, str]]:
    """Return the extension trials: (pilot id, scenario, effort, category), ids from P17."""
    targeted: Any = _targeted()
    rng = random.Random(EXTENSION_SEED)
    chosen: list[tuple[Scenario, float, str]] = []
    for gripper in grippers:
        objects = sorted({s.object_name for s in validate.development_scenarios(gripper)})
        fresh = [o for o in objects if o not in used.get(gripper, set())]
        others = [o for o in objects if o in used.get(gripper, set())]
        rng.shuffle(fresh)
        rng.shuffle(others)
        pool = fresh + others  # objects not yet in the pilot first
        design = extension_design(gripper)
        slots = [(c, load) for c in CATEGORIES for load in design[c]]
        for (category, load), object_name in zip(slots, pool[: len(slots)], strict=True):
            base = targeted.reference_scenario(gripper, object_name)
            if load == 'reference':
                scenario = replace(base, scenario_id=f'{base.scenario_id}{EXTENSION_TAG}')
            else:
                perturbation = next(
                    p for p in targeted.declared_perturbations()[gripper] if p.name == load
                )
                scenario = targeted.perturbed(base, perturbation, EXTENSION_TAG)
            chosen.append((scenario, rng.choice(validate.EFFORT_GRID[gripper]), category))
    first = 17
    order = list(range(len(chosen)))
    rng.shuffle(order)
    return [(f'P{first + order[i]:02d}', s, e, c) for i, (s, e, c) in enumerate(chosen)]


def choose(grippers: Sequence[str]) -> list[tuple[str, Scenario, float]]:
    """Return the pilot trials: (pilot id, scenario, initial effort), shuffled ids."""
    rng = random.Random(PILOT_SEED)
    chosen: list[tuple[Scenario, float]] = []
    for gripper in grippers:
        scenarios = validate.development_scenarios(gripper)
        for load in sorted({s.load.name for s in scenarios}):
            pool = sorted(
                (s for s in scenarios if s.load.name == load), key=lambda s: s.scenario_id
            )
            for scenario in rng.sample(pool, TRIALS_PER_LOAD):
                chosen.append((scenario, rng.choice(validate.EFFORT_GRID[gripper])))
    order = list(range(len(chosen)))
    rng.shuffle(order)
    return [(f'P{order[i] + 1:02d}', s, e) for i, (s, e) in enumerate(chosen)]


class FrameRecorder:
    """Keeps the operator camera's frames (simulation time stamps)."""

    def __init__(self) -> None:
        """Subscribe the operator camera."""
        self.node = rclpy.create_node(
            'operator_view_recorder', parameter_overrides=[retention.SIM_TIME]
        )
        self._lock = threading.Lock()
        self._frames: list[tuple[float, NDArray[np.uint8]]] = []
        self.node.create_subscription(ImageMessage, CAMERA_TOPIC, self._on_image, 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _on_image(self, message: ImageMessage) -> None:
        if message.encoding != 'rgb8':
            return
        image = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(
            message.height, message.width, 3
        )
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        with self._lock:
            self._frames.append((stamp, image.copy()))

    def wait_until(self, stamp: float, timeout: float) -> None:
        """Wait (wall time) for a frame stamped at or after ``stamp``."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self._frames and self._frames[-1][0] >= stamp:
                    return
            time.sleep(0.02)

    def take(self, start: float, end: float) -> list[tuple[float, NDArray[np.uint8]]]:
        """Return and forget the frames up to ``end`` (those from ``start`` on)."""
        with self._lock:
            frames = [(t, f) for t, f in self._frames if start <= t <= end]
            self._frames = [(t, f) for t, f in self._frames if t > end]
        return frames

    def close(self) -> None:
        """Stop spinning and destroy the node."""
        self.executor.shutdown(timeout_sec=1.0)
        self.thread.join(timeout=2.0)
        self.node.destroy_node()  # type: ignore[no-untyped-call]


def phase_at(stamp: float, events: dict[str, float], load: str) -> str:
    """Return the bench's task phase at ``stamp`` (no outcome information)."""
    if stamp < events['reference_end']:
        return 'at rest on the support'
    if stamp < events['support_removed']:
        return 'grasping'
    if stamp < events['load_start']:
        return 'support removed'
    if stamp < events['load_end']:
        return f'load applied: {load_text(load)}'
    if stamp <= events['trial_end']:
        return 'after the load'
    return 'end of trial'


def annotate(image: NDArray[np.uint8], text: str) -> NDArray[np.uint8]:
    """Return ``image`` with ``text`` drawn in a band at the top."""
    picture = Image.fromarray(image)
    draw = ImageDraw.Draw(picture)
    draw.rectangle((0, 0, picture.width, 18), fill=(0, 0, 0))
    draw.text((4, 3), text, fill=(255, 255, 255))
    return np.asarray(picture, dtype=np.uint8)


def write_recording(
    pilot_id: str,
    frames: Sequence[tuple[float, NDArray[np.uint8]]],
    events: dict[str, float],
    load: str,
    package: Path,
) -> dict[str, object]:
    """Write the video and contact sheet of one pilot trial; return their record."""
    if len(frames) < 2:
        raise RuntimeError(f'{pilot_id}: the operator camera delivered no recording')
    start = events['reference_start']
    duration = frames[-1][0] - frames[0][0]
    # Play in simulation time (real time for the operator), whatever the
    # camera's delivered rate was.
    fps = max(1, round((len(frames) - 1) / duration))
    with tempfile.TemporaryDirectory() as directory:
        frame_dir = Path(directory)
        for index, (stamp, frame) in enumerate(frames):
            caption = f'{pilot_id}  t = {stamp - start:5.2f} s  {phase_at(stamp, events, load)}'
            write_png(frame_dir / f'frame_{index:04d}.png', annotate(frame, caption))
        video = package / f'{pilot_id}.mp4'
        if not encode_video(frame_dir, fps, video):
            raise RuntimeError('ffmpeg is needed to encode the pilot videos')
    keys = {
        'rest': events['reference_end'],
        'grasped': events['support_removed'],
        'end of load': events['load_end'],
        'end of trial': events['trial_end'],
    }
    tiles = []
    for name, stamp in keys.items():
        nearest = min(frames, key=lambda item: abs(item[0] - stamp))[1]
        tiles.append(annotate(nearest, f'{pilot_id}  {name}'))
    sheet = package / f'{pilot_id}_contact_sheet.png'
    write_png(sheet, np.concatenate(tiles, axis=1))
    return {
        'video': video.name,
        'video_sha256': _sha256(video),
        'contact_sheet': sheet.name,
        'contact_sheet_sha256': _sha256(sheet),
        'frames': len(frames),
        'fps': fps,
        'duration_s': duration,
    }


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _tree_modified() -> bool | None:
    """Return whether tracked files differed from the commit (None: unknown)."""
    try:
        status = subprocess.run(
            ['git', 'status', '--porcelain', '--untracked-files=no'],
            cwd=REPOSITORY,
            capture_output=True,
            text=True,
            check=True,
        ).stdout
    except (OSError, subprocess.CalledProcessError):
        return None
    return bool(status.strip())


def _record_trials(
    trials: Sequence[tuple[str, Scenario, float]],
    scenarios: object,
    config: object,
    recorder: TrialRecorder,
    package: Path,
    sealed: Path,
) -> tuple[list[dict[str, object]], list[dict[str, object]], list[dict[str, object]], list[str]]:
    """Run and record ``trials``; return manifest entries, sealed map, launches, problems."""
    entries: list[dict[str, object]] = []
    sealed_map: list[dict[str, object]] = []
    launches: list[dict[str, object]] = []
    problems: list[str] = []
    rclpy.init()
    try:
        for pilot_id, scenario, effort in trials:
            gripper = scenario.gripper
            seed = zlib.crc32(f'{PILOT_SEED}:{pilot_id}'.encode())
            launches.append({'pilot_id': pilot_id, 'sensing_seed': seed})
            arguments = [
                'experimental_sensing:=true',
                f'sensing_seed:={seed}',
                'operator_view:=true',
            ]
            # One launch per pilot trial: a clean simulation for every recording.
            with retention.simulation(
                gripper, scenario.object_name, sealed / 'launch.log', 'anchored', arguments
            ):
                roles = bench.start_roles(
                    gripper, scenario.object_name, ADAPTIVE, bench.DEFAULT_ADAPTIVE_CONFIG
                )
                monitor = validate.BenchMonitor(gripper)
                monitor.wait_ready(len(validate.sensor_specs(gripper)))
                frames = FrameRecorder()
                try:
                    problem, row = validate.run_trial(
                        roles,
                        monitor,
                        scenario,
                        scenarios,
                        config,
                        effort,
                        {'subset': 'operator_pilot', 'case': 'grasp', 'pilot_id': pilot_id},
                        recorder,
                        sealed,
                        print,
                        sealed,
                    )
                    events = row['events']
                    assert isinstance(events, dict)
                    frames.wait_until(events['trial_end'] + RECORD_AFTER_S, 10.0)
                    taken = frames.take(
                        events['reference_start'], events['trial_end'] + RECORD_AFTER_S
                    )
                finally:
                    frames.close()
                    monitor.close()
                    roles.close()
            if problem:
                problems.append(problem)
            recording = write_recording(pilot_id, taken, events, scenario.load.name, package)
            entries.append(
                {
                    'pilot_id': pilot_id,
                    'gripper': gripper,
                    'load': load_text(scenario.load.name),
                    **recording,
                }
            )
            sealed_map.append(
                {'pilot_id': pilot_id, 'trial_id': row['trial_id'], 'initial_effort': effort}
            )
    finally:
        rclpy.utilities.try_shutdown()
    return entries, sealed_map, launches, problems


def record(output: Path, grippers: Sequence[str]) -> dict[str, object]:
    """Run the pilot trials and write the package and the sealed files."""
    package, sealed = output / 'package', output / 'sealed'
    package.mkdir(parents=True, exist_ok=True)
    sealed.mkdir(parents=True, exist_ok=True)
    scenarios = load_scenarios(V2_FILE)
    catalog = load_capabilities()
    config = load_adaptive_config(catalog, bench.DEFAULT_ADAPTIVE_CONFIG)
    trials = choose(grippers)
    metadata = run_metadata(
        [Path(V2_FILE), bench.DEFAULT_ADAPTIVE_CONFIG],
        seed=scenarios.seed,
        repository=REPOSITORY,
        extra={
            'harness': 'benchmarks/outcome_sensing/operator_pilot.py',
            'pilot': PILOT,
            'role': 'application',
        },
    )
    recorder = TrialRecorder(sealed / 'application.jsonl', metadata)
    entries, sealed_map, launches, problems = _record_trials(
        trials, scenarios, config, recorder, package, sealed
    )
    entries.sort(key=lambda e: str(e['pilot_id']))
    manifest: dict[str, object] = {
        'pilot': PILOT,
        'status': 'awaiting annotation',
        'trials': entries,
        'provenance': {
            'commit': metadata.get('git_commit'),
            'tree_modified': _tree_modified(),
            'harness': 'benchmarks/outcome_sensing/operator_pilot.py',
            'seed': PILOT_SEED,
            'camera': 'operator_view (experimental), rendered from the simulation',
            'observed_in': 'simulation',
        },
        'criterion': CRITERION.to_dict(),
    }
    write_package(package, manifest)
    sealed_record = {
        'pilot': PILOT,
        'map': sorted(sealed_map, key=lambda e: str(e['pilot_id'])),
        'launches': launches,
        'problems': problems,
        'metadata': metadata,
    }
    (sealed / 'pilot_map.json').write_text(
        json.dumps(sealed_record, indent=2, default=str) + '\n', encoding='utf-8'
    )
    return manifest


def write_package(package: Path, manifest: dict[str, object]) -> None:
    """Write the manifest, the instructions and the blank annotation template."""
    (package / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    (package / 'INSTRUCTIONS.md').write_text(
        (HERE / 'operator_instructions.md').read_text(encoding='utf-8'), encoding='utf-8'
    )
    trials = manifest['trials']
    assert isinstance(trials, list)
    with (package / 'annotations_template.csv').open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(COLUMNS)
        for entry in trials:
            writer.writerow([entry['pilot_id'], '', '', '', '', '', ''])


def extend(output: Path, grippers: Sequence[str]) -> dict[str, object]:
    """Record the extension trials (P17 on) into an existing pilot package."""
    package, sealed = output / 'package', output / 'sealed'
    manifest: dict[str, object] = json.loads(
        (package / 'manifest.json').read_text(encoding='utf-8')
    )
    sealed_record = json.loads((sealed / 'pilot_map.json').read_text(encoding='utf-8'))
    if 'extension' in manifest:
        raise SystemExit('the pilot is already extended')
    if (output / 'annotations.csv').exists() or (output / 'confirmations.jsonl').exists():
        raise SystemExit('the pilot has annotations: extend a new pilot instead')
    used: dict[str, set[str]] = {}
    for entry in sealed_record['map']:
        gripper, object_name = str(entry['trial_id']).split('-')[1:3]
        used.setdefault(gripper, set()).add(object_name)
    planned = choose_extension(grippers, used)
    scenarios = load_scenarios(V2_FILE)
    catalog = load_capabilities()
    config = load_adaptive_config(catalog, bench.DEFAULT_ADAPTIVE_CONFIG)
    metadata = run_metadata(
        [Path(V2_FILE), bench.DEFAULT_ADAPTIVE_CONFIG, _targeted_pilot()],
        seed=scenarios.seed,
        repository=REPOSITORY,
        extra={
            'harness': 'benchmarks/outcome_sensing/operator_pilot.py',
            'pilot': EXTENSION,
            'role': 'application',
        },
    )
    recorder = TrialRecorder(sealed / 'application.jsonl', metadata)
    entries, sealed_map, launches, problems = _record_trials(
        [(pid, scenario, effort) for pid, scenario, effort, _ in planned],
        scenarios,
        config,
        recorder,
        package,
        sealed,
    )
    category = {pid: c for pid, _, _, c in planned}
    for item in sealed_map:
        item['category'] = category[str(item['pilot_id'])]
        item['part'] = EXTENSION
    previous = manifest['trials']
    assert isinstance(previous, list)
    manifest['trials'] = sorted([*previous, *entries], key=lambda e: str(e['pilot_id']))
    manifest['extension'] = {
        'pilot': EXTENSION,
        'pilot_ids': sorted(str(e['pilot_id']) for e in entries),
        'commit': metadata.get('git_commit'),
        'tree_modified': _tree_modified(),
        'seed': EXTENSION_SEED,
    }
    write_package(package, manifest)
    sealed_record['map'] = sorted(
        [*sealed_record['map'], *sealed_map], key=lambda e: str(e['pilot_id'])
    )
    sealed_record['extension'] = {
        'launches': launches,
        'problems': problems,
        'design': {g: extension_design(g) for g in grippers},
        'metadata': metadata,
    }
    (sealed / 'pilot_map.json').write_text(
        json.dumps(sealed_record, indent=2, default=str) + '\n', encoding='utf-8'
    )
    return manifest


def _targeted_pilot() -> Path:
    """Return the design pilot results the extension's loads come from."""
    targeted: Any = _targeted()
    return Path(targeted.PILOT_RESULTS)


PACKAGE_KEYS = frozenset({'pilot', 'status', 'trials', 'provenance', 'criterion', 'extension'})
TRIAL_KEYS = frozenset(
    {
        'pilot_id',
        'gripper',
        'load',
        'video',
        'video_sha256',
        'contact_sheet',
        'contact_sheet_sha256',
        'frames',
        'fps',
        'duration_s',
    }
)
SEALED_WORDS = (
    'retained',
    'lost_during',
    'excessive_displacement',
    'no_contact',
    'bench success',
    'bench failure',
    'initial_effort',
    'category',
    'trial_id',
)


def audit_package(output: Path) -> list[str]:
    """Return what in the operator package could reveal a sealed result (empty: blind)."""
    package = output / 'package'
    sealed = json.loads((output / 'sealed' / 'pilot_map.json').read_text(encoding='utf-8'))
    manifest = json.loads((package / 'manifest.json').read_text(encoding='utf-8'))
    findings: list[str] = []
    if set(manifest) - PACKAGE_KEYS:
        findings.append(f'manifest keys {sorted(set(manifest) - PACKAGE_KEYS)}')
    ids = [str(t['pilot_id']) for t in manifest['trials']]
    if sorted(ids) != sorted(str(e['pilot_id']) for e in sealed['map']):
        findings.append('the manifest and the sealed map list different trials')
    expected = {'INSTRUCTIONS.md', 'annotations_template.csv', 'manifest.json'}
    for trial in manifest['trials']:
        if set(trial) - TRIAL_KEYS:
            findings.append(f'{trial["pilot_id"]}: keys {sorted(set(trial) - TRIAL_KEYS)}')
        for name, digest in (
            (trial['video'], trial['video_sha256']),
            (trial['contact_sheet'], trial['contact_sheet_sha256']),
        ):
            expected.add(name)
            path = package / name
            if not path.is_file() or _sha256(path) != digest:
                findings.append(f'{name}: missing or not the recorded file')
    extra = sorted({p.name for p in package.iterdir()} - expected)
    if extra:
        findings.append(f'unexpected files {extra}')
    # Sealed values: trial ids, object names, efforts and evaluator labels.
    secrets = {str(e['trial_id']) for e in sealed['map']}
    secrets |= {str(e['trial_id']).split('-')[2] for e in sealed['map']}
    texts = {
        name: (package / name).read_text(encoding='utf-8')
        for name in ('INSTRUCTIONS.md', 'annotations_template.csv', 'manifest.json')
    }
    for name, text in texts.items():
        for word in (*sorted(secrets), *SEALED_WORDS):
            if word in text:
                findings.append(f'{name} mentions {word!r}')
    with (package / 'annotations_template.csv').open(encoding='utf-8', newline='') as stream:
        rows = list(csv.reader(stream))
    if tuple(rows[0]) != COLUMNS or sorted(r[0] for r in rows[1:]) != sorted(ids):
        findings.append('the template does not list every trial once')
    if any(any(cell for cell in r[1:]) for r in rows[1:]):
        findings.append('the template is not blank')
    if manifest['status'] != 'awaiting annotation':
        findings.append(f'status {manifest["status"]!r}')
    return findings


class AnnotationError(ValueError):
    """A completed annotation file that cannot be ingested."""


def read_annotations(path: Path, pilot_ids: Sequence[str]) -> list[dict[str, str]]:
    """Return the validated rows of a completed annotation file."""
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != COLUMNS:
            raise AnnotationError(f'columns must be {COLUMNS}')
        rows = [dict(row) for row in reader]
    seen = [row['pilot_id'] for row in rows]
    if sorted(seen) != sorted(pilot_ids):
        raise AnnotationError('every pilot trial needs exactly one row')
    for row in rows:
        where = row['pilot_id']
        if not row['annotator_id'].strip() or not row['annotator_id'].replace('_', '').isalnum():
            raise AnnotationError(f'{where}: annotator_id must be letters, digits or _')
        if row['outcome'] not in OUTCOMES:
            raise AnnotationError(f'{where}: outcome must be one of {OUTCOMES}')
        if row['observed_failure_phase'] not in PHASES:
            raise AnnotationError(f'{where}: observed_failure_phase must be one of {PHASES}')
        if (row['outcome'] == 'failure') == (row['observed_failure_phase'] == 'none'):
            raise AnnotationError(f'{where}: a failure names its phase; other outcomes say none')
        if row['confidence'] not in CONFIDENCE:
            raise AnnotationError(f'{where}: confidence must be one of {CONFIDENCE}')
        annotation_time(row['annotated_at_utc'], where)
    return rows


def annotation_time(text: str, where: str = '') -> float:
    """Return the annotation time (ISO 8601 with a UTC offset) as epoch seconds."""
    try:
        moment = datetime.fromisoformat(text)
    except ValueError as error:
        raise AnnotationError(f'{where}: annotated_at_utc is not ISO 8601') from error
    if moment.tzinfo is None:
        raise AnnotationError(f'{where}: annotated_at_utc needs a UTC offset')
    return moment.timestamp()


def confirmations_of(
    rows: Sequence[dict[str, str]],
    records: dict[str, dict[str, object]],
    received_at: float,
) -> list[Confirmation]:
    """Return the operator confirmations of the success and failure rows."""
    confirmations = []
    for row in rows:
        if row['outcome'] == 'unknown':
            continue
        experience = convert(records[row['pilot_id']])
        confirmations.append(
            Confirmation(
                trial_ref=experience.trial_ref,
                experience_id=experience.experience_id,
                kind=ConfirmationKind.OPERATOR,
                source_id=f'operator:{row["annotator_id"].lower()}',
                authentication=Authentication.CONFIGURED,
                criterion=CRITERION,
                outcome=ConfirmedOutcome(row['outcome']),
                grasp_causality=GraspCausality.ESTABLISHED,
                reliability=Reliability.DIRECT,
                observed_at=annotation_time(row['annotated_at_utc']),
                received_at=received_at,
                synthetic=False,
                note=(
                    f'{PILOT} {row["pilot_id"]}, observed in simulation (rendered), '
                    f'confidence {row["confidence"]}; {row["note"]}'.strip()
                ),
            )
        )
    return confirmations


def ingest(output: Path, annotations: Path) -> dict[str, object]:
    """Validate the annotations, write confirmations and the offline agreement."""
    manifest = json.loads((output / 'package' / 'manifest.json').read_text(encoding='utf-8'))
    sealed = json.loads((output / 'sealed' / 'pilot_map.json').read_text(encoding='utf-8'))
    pilot_ids = [str(entry['pilot_id']) for entry in manifest['trials']]
    rows = read_annotations(annotations, pilot_ids)
    trial_of = {str(e['pilot_id']): str(e['trial_id']) for e in sealed['map']}
    applications = {
        str(r['trial_id']): r
        for r in (
            json.loads(line)
            for line in (output / 'sealed' / 'application.jsonl')
            .read_text(encoding='utf-8')
            .splitlines()
            if line
        )
        if 'trial_id' in r
    }
    records = {
        pid: applications[trial] for pid, trial in trial_of.items() if trial in applications
    }
    confirmations = confirmations_of(rows, records, time.time())
    with (output / 'confirmations.jsonl').open('w', encoding='utf-8') as stream:
        for confirmation in confirmations:
            stream.write(confirmation.canonical_json() + '\n')
    v2 = {
        str(r['trial_id']): str(r['classification'])
        for r in (
            json.loads(line)
            for line in (output / 'sealed' / 'evaluation_v2.jsonl')
            .read_text(encoding='utf-8')
            .splitlines()
            if line
        )
    }
    bench_verdict = {
        str(r['trial_id']): str(r['assessment']['outcome'])
        for r in (
            json.loads(line)
            for line in (output / 'sealed' / 'sensing.jsonl')
            .read_text(encoding='utf-8')
            .splitlines()
            if line
        )
    }
    table = [
        {
            'pilot_id': row['pilot_id'],
            'operator': row['outcome'],
            'v2': v2.get(trial_of[row['pilot_id']]),
            'v2_reference': validate_reference(v2.get(trial_of[row['pilot_id']])),
            'bench': bench_verdict.get(trial_of[row['pilot_id']]),
        }
        for row in rows
    ]
    result = {'pilot': PILOT, 'confirmations': len(confirmations), 'agreement': table}
    (output / 'agreement.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    return result


def validate_reference(classification: str | None) -> str | None:
    """Return the v2 reference outcome (see analyse_validation.REFERENCE)."""
    reference = {
        'retained': 'success',
        'lost_during_grasp': 'failure',
        'lost_during_support_removal': 'failure',
        'lost_during_load': 'failure',
        'excessive_displacement': 'failure',
    }
    return None if classification is None else reference.get(classification)


def main(argv: Sequence[str] | None = None) -> int:
    """Record the pilot or ingest its annotations."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    commands = parser.add_subparsers(dest='command', required=True)
    recording = commands.add_parser('record')
    recording.add_argument('--output', type=Path, required=True)
    recording.add_argument('--gripper', action='append', default=[])
    extending = commands.add_parser('extend')
    extending.add_argument('--output', type=Path, required=True)
    extending.add_argument('--gripper', action='append', default=[])
    auditing = commands.add_parser('audit')
    auditing.add_argument('output', type=Path)
    ingesting = commands.add_parser('ingest')
    ingesting.add_argument('output', type=Path)
    ingesting.add_argument('annotations', type=Path)
    args = parser.parse_args(argv)
    if args.command == 'record':
        manifest = record(args.output, args.gripper or sorted(validate.EFFORT_GRID))
        trials = manifest['trials']
        count = len(trials) if isinstance(trials, list) else 0
        print(f'{count} pilot trials recorded; awaiting annotation')
    elif args.command == 'extend':
        manifest = extend(args.output, args.gripper or sorted(validate.EFFORT_GRID))
        trials = manifest['trials']
        count = len(trials) if isinstance(trials, list) else 0
        print(f'{count} pilot trials in the package; awaiting annotation')
    elif args.command == 'audit':
        findings = audit_package(args.output)
        print('\n'.join(findings) if findings else 'the package is blind')
        return 1 if findings else 0
    else:
        result = ingest(args.output, args.annotations)
        print(json.dumps(result, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())

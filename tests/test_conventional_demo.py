"""The conventional grasping demo's summary (no ROS: synthetic records)."""

import importlib.util
from pathlib import Path
import sys
from types import ModuleType

REPO_ROOT = Path(__file__).resolve().parents[1]


def _demo() -> ModuleType:
    path = REPO_ROOT / 'scripts' / 'demo_conventional_grasping.py'
    spec = importlib.util.spec_from_file_location('demo_conventional_grasping', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses look their module up
    spec.loader.exec_module(module)
    return module


def _record(label: str, reason: str, aperture: float, status: str) -> dict[str, object]:
    reading = {'value': aperture, 'status': status, 'unit': 'm', 'reason': ''}
    final = {'observation': {'readings': {'aperture': reading}}}
    return {
        'commands': [
            {'operation': 'open', 'result': {'status': 'succeeded', 'final_observation': final}},
            {'operation': 'grasp', 'result': {'status': 'succeeded', 'final_observation': final}},
        ],
        'outcome': {'label': label, 'reason': reason},
    }


def test_the_summary_reports_application_outcomes_without_success_claims() -> None:
    demo = _demo()
    franka, robotiq = demo.SCENARIOS[0], demo.SCENARIOS[1]
    text = demo.summary(
        [
            (franka, [_record('unknown', 'no evidence about the object', 0.0490, 'measured')]),
            (robotiq, []),
        ]
    )
    rows = [line for line in text.splitlines() if line.startswith('| franka')]
    assert rows and '49.0 mm (measured)' in rows[0] and '| unknown |' in rows[0]
    assert 'grasp succeeded' in rows[0]  # an execution status, reported as such
    assert 'no record (see the log)' in text
    prose = ' '.join(text.split())  # the notes wrap across lines
    assert 'not a successful grasp' in prose and 'Nothing here is an evaluator label' in prose


def test_scenarios_cover_both_grippers_with_and_without_an_object() -> None:
    scenarios = _demo().SCENARIOS
    assert {s.gripper for s in scenarios} == {'franka_hand', 'robotiq_2f85'}
    assert {bool(s.simulated_object) for s in scenarios} == {True, False}
    assert len({s.name for s in scenarios}) == len(scenarios)

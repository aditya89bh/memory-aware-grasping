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
Similarity-weighted medoid selection (05A C15).

Past trials are fixture variants of real trial records; all
confirmations are SYNTHETIC (memory_fixtures). The tests check the
selection rule, not that any selected parameter works.
"""

from __future__ import annotations

import copy
from itertools import permutations
from pathlib import Path
from typing import Any

from grasping_control.memory.context import ContextValue
from grasping_control.memory.eligibility import assess_eligibility
from grasping_control.memory.experience import Experience
from grasping_control.memory.medoid import MedoidSelection, select_medoid
from grasping_control.memory.parameters import RECOMMENDABLE
from grasping_control.memory.selection_config import (
    parse_selection_config,
    SelectionConfigError,
)
from memory_fixtures import baseline, confirmed, D, retrieved, SELECTION, SUCCESS, trial
import pytest
from test_adaptive_controller import CONFIG
import yaml


def _select(trials: list[Experience], gripper: str = 'franka_hand') -> MedoidSelection:
    entries = [(t, confirmed(t, SUCCESS)) for t in trials]
    eligibility = assess_eligibility(retrieved(entries, gripper), baseline(gripper), SELECTION)
    return select_medoid(eligibility, SELECTION)


def _mass(kg: float) -> dict[str, ContextValue | None]:
    return {'mass_kg': ContextValue(D, kg, 'kg')}


def test_the_selection_section_is_provisional_and_documented() -> None:
    assert SELECTION.method == 'similarity_weighted_medoid'
    assert SELECTION.distance_scales == dict.fromkeys(RECOMMENDABLE, 0.2)
    assert SELECTION.status == 'provisionally_frozen'


def test_inactive_memory_selects_nothing() -> None:
    result = _select([trial(1), trial(2)])
    assert result.chosen is None and result.parameters is None
    assert result.reasons[0].startswith('memory inactive')


def test_the_medoid_is_the_middle_observed_tuple() -> None:
    result = _select([trial(1, effort=18.0), trial(2, effort=20.0), trial(3, effort=22.0)])
    assert result.chosen is not None and result.chosen.experience_id == trial(2).experience_id
    assert result.parameters is not None and result.parameters.initial_effort == 20.0


def test_the_selection_is_never_an_average() -> None:
    trials = [trial(1, effort=17.0), trial(2, effort=17.0), trial(3, effort=23.0)]
    result = _select(trials)
    observed = {t.initial_parameters.effort for t in trials}
    assert result.parameters is not None
    assert result.parameters.initial_effort in observed
    assert result.parameters.initial_effort == 17.0  # the mean, 19, was never run


def test_a_tuple_is_selected_whole_from_one_trial() -> None:
    trials = [
        trial(1, effort=17.0, contact_speed=0.05),
        trial(2, effort=20.0, contact_speed=0.045),
        trial(3, effort=23.0, contact_speed=0.055),
    ]
    result = _select(trials)
    assert result.chosen is not None and result.parameters is not None
    source = next(t for t in trials if t.experience_id == result.chosen.experience_id)
    assert result.parameters.initial_effort == source.initial_parameters.effort
    assert result.parameters.contact_speed == source.initial_parameters.contact_speed


def test_the_distance_is_the_mean_share_of_the_baseline() -> None:
    result = _select([trial(1, effort=18.0), trial(2, effort=20.0), trial(3, effort=22.0)])
    by_id = {c.experience_id: c for c in result.candidates}
    first = by_id[trial(1).experience_id]
    # |18 - 22| / (0.20 * 20) = 1 share on one of five parameters.
    assert first.distances[trial(3).experience_id] == pytest.approx(1.0 / 5)
    assert first.distances[trial(1).experience_id] == 0.0
    assert first.cost == pytest.approx(0.5 / 5 + 1.0 / 5)  # similarity 1 each


def test_more_similar_trials_weigh_more() -> None:
    # Two tuples run by two trials each; the trials at effort 23 declared a
    # less similar mass, so the cluster at 17 is the medoid.
    trials = [
        trial(1, effort=17.0),
        trial(2, effort=17.0),
        trial(3, objects=_mass(0.30), effort=23.0),
        trial(4, objects=_mass(0.30), effort=23.0),
    ]
    result = _select(trials)
    assert result.parameters is not None and result.parameters.initial_effort == 17.0
    assert result.chosen is not None
    assert result.chosen.experience_id == trial(2).experience_id  # tie: the more recent


def test_equal_costs_go_to_the_more_similar_trial() -> None:
    trials = [trial(1), trial(2), trial(3, objects=_mass(0.27))]
    result = _select(trials)
    assert [c.experience_id for c in result.candidates] == [
        trial(2).experience_id,
        trial(1).experience_id,
        trial(3).experience_id,
    ]


def test_the_selection_does_not_depend_on_the_input_order() -> None:
    trials = [
        trial(1, effort=18.0),
        trial(2, effort=19.0),
        trial(3, objects=_mass(0.28), effort=21.0),
        trial(4, effort=22.0),
    ]
    chosen = {
        _select(list(order)).chosen.experience_id  # type: ignore[union-attr]
        for order in permutations(trials)
    }
    assert len(chosen) == 1


def test_an_incomplete_tuple_is_not_a_candidate() -> None:
    trials = [trial(1), trial(2), trial(3), trial(4, hold_effort=None)]
    result = _select(trials)
    assert result.chosen is not None
    assert [i for i, _ in result.excluded] == [trial(4).experience_id]
    assert 'not executable as observed' in result.excluded[0][1]
    assert trial(4).experience_id not in {c.experience_id for c in result.candidates}


def test_too_few_complete_tuples_fall_back() -> None:
    result = _select([trial(1), trial(2), trial(3, hold_effort=None)])
    assert result.chosen is None
    assert result.reasons == ('2 complete supporting tuple(s); 3 needed',)


def test_the_robotiq_selects_in_native_units() -> None:
    gripper = 'robotiq_2f85'
    trials = [
        trial(1, gripper, effort=2.2),
        trial(2, gripper, effort=2.5),
        trial(3, gripper, effort=2.9),
    ]
    result = _select(trials, gripper)
    assert result.parameters is not None
    assert result.parameters.initial_effort == 2.5
    assert result.parameters.effort_unit == baseline(gripper).parameters.effort_unit


def test_the_selection_is_recorded() -> None:
    result = _select([trial(1), trial(2), trial(3)]).to_dict()
    assert result['version'] == 'memory-medoid/1'
    assert result['method'] == 'similarity_weighted_medoid'
    assert len(result['candidates']) == 3  # type: ignore[arg-type]
    assert result['chosen'] == trial(3).experience_id


def _raw() -> dict[str, Any]:
    data = yaml.safe_load((Path(CONFIG) / 'memory_selection.yaml').read_text())
    assert isinstance(data, dict)
    return copy.deepcopy(data)


@pytest.mark.parametrize(
    'change',
    [
        lambda d: d['selection'].update(method='mean'),
        lambda d: d['selection']['distance_scales'].pop('hold_effort'),
        lambda d: d['selection']['distance_scales'].update(initial_effort=0.0),
        lambda d: d['selection']['distance_scales'].update(approach_until_margin_m=0.2),
        lambda d: d.pop('selection'),
    ],
)
def test_a_malformed_selection_section_is_refused(change: Any) -> None:  # noqa: ANN401
    data = _raw()
    change(data)
    with pytest.raises(SelectionConfigError):
        parse_selection_config(data)

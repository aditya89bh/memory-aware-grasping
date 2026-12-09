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
The declared observation boundary (grasping_simulation.observations).

Evaluator topics live only under the evaluator namespace, the policy-visible
topics never do, and the robot description and launch file route the
simulator's ground truth to the declared evaluator topics. The ROS 2 graph
is checked in test_evaluator_ground_truth.py and grasping_control's
test_observation_boundary_ros.py.
"""

from pathlib import Path
import re

from grasping_simulation import observations
import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_evaluator_and_policy_topics_are_disjoint() -> None:
    assert all(observations.is_evaluator_topic(topic) for topic in observations.EVALUATOR_TOPICS)
    assert all(
        observations.is_evaluator_topic(topic) for topic in observations.EVALUATOR_TOOL_TOPICS
    )
    policy = [*observations.POLICY_TOPICS, *observations.POLICY_INTERFACES]
    assert not [topic for topic in policy if observations.is_evaluator_topic(topic)]
    assert not observations.is_evaluator_topic('/evaluatorx')


def test_remapped_topics_are_declared_evaluator_topics() -> None:
    for source, target in observations.EVALUATOR_REMAPPINGS.items():
        assert not observations.is_evaluator_topic(source)
        assert target in {
            **observations.EVALUATOR_TOPICS,
            **observations.EVALUATOR_TOOL_TOPICS,
            **observations.EVALUATOR_SERVICES,
        }


def test_evaluator_services_are_in_the_evaluator_namespace() -> None:
    assert all(observations.is_evaluator_topic(name) for name in observations.EVALUATOR_SERVICES)
    assert set(observations.EVALUATOR_SERVICES) <= set(observations.EVALUATOR_REMAPPINGS.values())


def test_object_odometry_goes_to_the_evaluator() -> None:
    xacro = (PACKAGE_ROOT / 'urdf' / 'mujoco_system.xacro').read_text(encoding='utf-8')
    (topic,) = re.findall(r'<param name="odom_topic">([^<]+)</param>', xacro)
    assert topic in observations.EVALUATOR_TOPICS


def test_launch_remaps_only_the_simulator_node() -> None:
    launch = (PACKAGE_ROOT / 'launch' / 'simulation.launch.py').read_text(encoding='utf-8')
    # The remapping rule is built from the declared mapping, scoped to the
    # simulator node (node-name prefix), not applied to every node.
    assert "f'{observations.SIMULATOR_NODE}:{source}'" in launch
    assert 'observations.EVALUATOR_REMAPPINGS' in launch


def test_every_policy_topic_has_a_type() -> None:
    assert set(observations.POLICY_TOPIC_TYPES) == set(observations.POLICY_TOPICS)


def test_bridge_forwards_policy_topics_only() -> None:
    configuration = observations.bridge_configuration(5, 6)
    assert configuration['from_domain'] == 5
    assert configuration['to_domain'] == 6
    topics = configuration['topics']
    assert isinstance(topics, dict)
    assert {f'/{topic}' for topic in topics} == set(observations.POLICY_TOPICS)
    assert not any(observations.is_evaluator_topic(f'/{topic}') for topic in topics)


def test_bridge_needs_two_domains() -> None:
    with pytest.raises(ValueError, match='must differ'):
        observations.bridge_configuration(5, 5)

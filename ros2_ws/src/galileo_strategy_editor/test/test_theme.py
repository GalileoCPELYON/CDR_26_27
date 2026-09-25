# Copyright 2026 Équipe Galileo
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The editor reads, writes and times themes exactly as the engine expects."""

import math
from pathlib import Path

from galileo_config.geometry import Pose
from galileo_strategy_editor.theme import (
    dump_points,
    estimate,
    leg_duration,
    load_points,
    load_walls,
    Motion,
    parse_tree,
    Plan,
    problems,
    render_tree,
    Step,
)
import pytest

DEMO = Path(__file__).resolve().parents[2] / 'galileo_strategy' / 'themes' / 'demo'
MOTION = Motion(v_max=0.4, w_max=2.0, linear_accel=0.8, angular_accel=4.0)
START = Pose(0.25, 1.0, 0.0)


def test_the_demo_theme_is_editable() -> None:
    # The team edits the demo: only its shape is pinned, not its places.
    plan = parse_tree((DEMO / 'tree.xml').read_text(encoding='utf-8'))
    assert plan is not None
    points = load_points((DEMO / 'points.yaml').read_text(encoding='utf-8'))
    assert points
    assert problems(plan, points) == []


def test_render_then_parse_gives_the_same_plan() -> None:
    plan = Plan([Step(target='a'), Step(seconds=2.5), Step(target='b')], 'a', 30.0)
    assert parse_tree(render_tree(plan)) == plan
    assert parse_tree(render_tree(Plan())) == Plan()


def test_points_survive_a_round_trip() -> None:
    points = {'tour_a': Pose(0.9, 1.4, 0.0), 'pile': Pose(1.2, 0.5, -math.pi / 2)}
    loaded = load_points(dump_points(points))
    assert list(loaded) == list(points)
    assert loaded['pile'].theta == pytest.approx(-math.pi / 2, abs=1e-4)
    assert load_walls(dump_points(points, {'pile': 'south'})) == {'pile': 'south'}
    assert load_walls(dump_points(points)) == {}


def test_a_failed_step_is_skipped_and_the_tour_goes_on() -> None:
    text = render_tree(Plan([Step(target='a'), Step(seconds=1.0)]))
    assert '<ForceSuccess><NavigateTo target="a"/></ForceSuccess>' in text
    assert '<ForceSuccess><Wait seconds="1"/></ForceSuccess>' in text


def test_a_tree_written_before_skipping_still_opens() -> None:
    text = render_tree(Plan([Step(target='a')])).replace(
        '<ForceSuccess><NavigateTo target="a"/></ForceSuccess>', '<NavigateTo target="a"/>')
    assert parse_tree(text) == Plan([Step(target='a')])


def test_a_hand_written_tree_is_left_alone() -> None:
    assert parse_tree('<root><BehaviorTree ID="X"><Sequence/></BehaviorTree></root>') is None
    assert parse_tree('not xml') is None


def test_a_leg_turns_drives_and_turns() -> None:
    straight = leg_duration(START, Pose(1.25, 1.0, 0.0), MOTION)
    assert straight == pytest.approx(1.0 / 0.4 + 0.4 / 0.8)
    turned = leg_duration(START, Pose(0.25, 2.0, 0.0), MOTION)
    assert turned > leg_duration(START, Pose(0.25, 2.0, math.pi / 2), MOTION)


def test_the_timeline_cuts_the_tour_when_the_margin_is_reached() -> None:
    points = {'far': Pose(2.5, 1.0, 0.0)}
    plan = Plan([Step(target='far'), Step(seconds=70.0), Step(target='far')], 'start', 25.0)
    timing = estimate(plan, points, START, MOTION, duration=100.0)
    assert timing.cut_at == 1
    assert timing.home_arrival > timing.step_ends[-1]
    quick = estimate(Plan([Step(target='far')]), points, START, MOTION, duration=100.0)
    assert quick.cut_at is None


def test_unknown_places_and_negative_values_are_reported() -> None:
    plan = Plan([Step(target='nowhere'), Step(seconds=-1.0)], home='lost', home_margin=-2.0)
    assert len(problems(plan, {})) == 4

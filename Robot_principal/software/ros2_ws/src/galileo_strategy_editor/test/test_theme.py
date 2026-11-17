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

from dataclasses import replace
import math
from pathlib import Path
import re
from typing import Optional

from galileo_config import installed_config_paths, load_project_config
from galileo_config.geometry import Pose
from galileo_strategy_editor.motion import Roads
from galileo_strategy_editor.sequences import Action, Kind, parse_sequences, Sequence
from galileo_strategy_editor.theme import (
    dump_points,
    estimate,
    leg_duration,
    load_anchors,
    load_points,
    load_walls,
    map_steps,
    MAX_RETRIES,
    Motion,
    parse_tree,
    Plan,
    plan_carried,
    plan_route,
    problems,
    render_tree,
    Step,
)
import pytest

WALLS_THEME = Path(__file__).resolve().parents[2] / 'galileo_strategy' / 'themes' / 'walls'
MOTION = Motion(v_max=0.4, w_max=2.0, linear_accel=0.8, angular_accel=4.0)
START = Pose(0.25, 1.0, 0.0)


def test_the_walls_theme_is_editable() -> None:
    # The team edits the walls theme: only its shape is pinned, not its places.
    plan = parse_tree((WALLS_THEME / 'tree.xml').read_text(encoding='utf-8'))
    assert plan is not None
    points = load_points((WALLS_THEME / 'points.yaml').read_text(encoding='utf-8'))
    assert points
    sequences = {
        sequence.name: sequence for path in sorted((WALLS_THEME / 'sequences').glob('*.xml'))
        for sequence in parse_sequences(path.read_text(encoding='utf-8'), path.name)
    }
    config = load_project_config(*installed_config_paths())
    roles = {
        name: config.element_role(element) or ''
        for name, element in load_anchors(
            (WALLS_THEME / 'points.yaml').read_text(encoding='utf-8')).items()
    }
    walls = load_walls((WALLS_THEME / 'points.yaml').read_text(encoding='utf-8'))
    assert problems(
        plan, points, sequences, walls=walls, roles=roles,
        actuators=config.robot.actuators) == []


def test_render_then_parse_gives_the_same_plan() -> None:
    plan = Plan([Step(target='a'), Step(seconds=2.5), Step(target='b')], 'a', 30.0)
    assert parse_tree(render_tree(plan)) == plan
    assert parse_tree(render_tree(Plan())) == Plan()
    raised = Plan([Step(target='a')], 'a', 30.0, before_home=('lift', 'carry'))
    assert parse_tree(render_tree(raised)) == raised
    # Home by a sequence when its flags allow, else to each place in turn.
    by = replace(raised, home_by=Step(sequence='Fetch', when=(('held', False),)),
                 home_otherwise='b')
    assert parse_tree(render_tree(by)) == by
    assert '<Fallback name="home">' in render_tree(by)
    timed = replace(by, home_by=Step(sequence='Fetch', time_above=18.0, when=(('held', False),)))
    assert parse_tree(render_tree(timed)) == timed
    unguarded = replace(raised, home_by=Step(sequence='Fetch'))
    assert parse_tree(render_tree(unguarded)) == unguarded


def test_the_return_first_moves_its_actuator_whatever_ended_the_tour() -> None:
    text = render_tree(Plan([Step(target='a')], before_home=('lift', 'carry')))
    lines = [line.strip() for line in text.splitlines()]
    start = lines.index('<AlwaysSuccess name="give_up_the_tour"/>')
    assert lines[start:start + 6] == [
        '<AlwaysSuccess name="give_up_the_tour"/>',
        '</Fallback>',
        '<ForceSuccess>',
        '<MoveActuator actuator="lift" position="carry"/>',
        '</ForceSuccess>',
        '<RetryUntilSuccessful num_attempts="3">',
    ]
    move = '<MoveActuator actuator="lift" position="carry"/>'
    for broken in (
        text.replace(move, move + move),
        text.replace(' position="carry"', ''),
        text.replace('<ForceSuccess>\n        ' + move + '\n      </ForceSuccess>', move),
    ):
        assert parse_tree(broken) is None


def test_the_move_before_home_is_checked_timed_and_carried() -> None:
    config = load_project_config(*installed_config_paths())
    actuators = config.robot.commandable_actuators
    plan = Plan([Step(seconds=1.0)])
    assert problems(replace(plan, before_home=('lift', 'carry')), {}, actuators=actuators) == []
    assert problems(replace(plan, before_home=('lift', 'top')), {}, actuators=actuators) == [
        'avant le retour : lift n’a pas de position « top »']
    assert problems(replace(plan, before_home=('arm', 'up')), {}, actuators=actuators) == [
        'avant le retour : actionneur inconnu « arm »']
    lift = actuators['lift']
    raised = estimate(
        replace(plan, before_home=('lift', 'carry')), {}, START, MOTION, 100.0,
        actuators=actuators)
    still = estimate(plan, {}, START, MOTION, 100.0, actuators=actuators)
    assert raised.home_arrival - still.home_arrival == pytest.approx(
        lift.travel_time(lift.positions[lift.initial], lift.positions['carry']))
    pumps = {name: actuators[name] for name in MOTION.on(config).pumps}
    pump = next(iter(pumps))
    holding = {'Hold': Sequence('Hold', actions=[
        Action(Kind.ACTUATOR, actuator=pump, position='suction')])}
    plan = Plan([Step(sequence='Hold')])
    assert plan_carried(plan, holding, pumps) == [False, True]
    assert plan_carried(
        replace(plan, before_home=(pump, 'release')), holding, pumps) == [False, False]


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


def test_a_tree_with_different_failure_semantics_is_read_only() -> None:
    text = render_tree(Plan([Step(target='a')])).replace(
        '<ForceSuccess><NavigateTo target="a"/></ForceSuccess>', '<NavigateTo target="a"/>')
    assert parse_tree(text) is None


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


# A step with every decision, the shape of a tour that chooses (ADR-036).
DECIDED = Step(
    target='a', time_above=30.0, when=(('holding', False), ('seen', True)),
    retries=2, retry_wait=1.5, otherwise=Step(target='b'), then=(('holding', True),),
)


@pytest.mark.parametrize('step', [
    DECIDED,
    Step(target='a', time_above=40.0),
    Step(target='a', when=(('holding', True),)),
    Step(target='a', retries=1),
    Step(target='a', otherwise=Step(sequence='Pick', places=(('place', 'b'),))),
    Step(sequence='Pick', places=(('place', 'a'),), then=(('holding', False),)),
    Step(seconds=2.0, time_above=10.0, then=(('seen', True),)),
])
def test_every_decision_survives_a_round_trip(step: Step) -> None:
    plan = Plan([Step(target='a'), step, Step(seconds=1.0)], 'a', 20.0)
    assert parse_tree(render_tree(plan)) == plan


def test_a_decided_step_is_written_as_the_engine_plays_it() -> None:
    text = render_tree(Plan([DECIDED]))
    lines = [line.strip() for line in text.splitlines()]
    start = lines.index('<ForceSuccess>')
    # Each retry and the alternative check the flags again: the first
    # attempt may have changed them before it failed, a stack taken say.
    guards = ['<FlagIs flag="holding" value="false"/>', '<FlagIs flag="seen"/>']
    retry = ['<Sequence>', '<FailedBecause reason="blocked"/>', *guards,
             '<Wait seconds="1.5"/>', '<NavigateTo target="a"/>', '</Sequence>']
    expected = [
        '<ForceSuccess>',
        '<Sequence>',
        '<TimeRemainingAbove seconds="30"/>',
        *guards,
        '<Fallback>',
        '<NavigateTo target="a"/>',
        *retry,
        *retry,
        '<Sequence>', *guards, '<NavigateTo target="b"/>', '</Sequence>',
        '</Fallback>',
        '<SetFlag flag="holding"/>',
        '</Sequence>',
    ]
    assert lines[start:start + len(expected)] == expected


def test_retries_that_do_not_check_the_flags_again_leave_the_tree_alone() -> None:
    # Written before the retries checked the step's flags: read-only, so
    # that saving never changes what an older tree plays without a word.
    text = render_tree(Plan([DECIDED]))
    retry_guards = re.compile(
        r'(<FailedBecause reason="blocked"/>)\s*<FlagIs flag="holding" value="false"/>'
        r'\s*<FlagIs flag="seen"/>')
    unguarded, count = retry_guards.subn(r'\1', text)
    assert count == 2
    assert parse_tree(unguarded) is None


def test_a_decision_the_editor_did_not_write_leaves_the_tree_alone() -> None:
    text = render_tree(Plan([DECIDED]))
    for broken in (
        text.replace('reason="blocked"', 'reason="timeout"', 1),
        text.replace('<Wait seconds="1.5"/>', '<Wait seconds="3"/>', 1),
        text.replace('<FlagIs flag="seen"/>', '<FlagIs flag="seen" value="maybe"/>'),
    ):
        assert parse_tree(broken) is None


def test_the_timeline_skips_what_time_or_flags_forbid() -> None:
    points = {'a': Pose(1.0, 1.0, 0.0), 'b': Pose(1.5, 1.0, 0.0)}
    plan = Plan([
        Step(target='a', then=(('holding', True),)),
        Step(target='b', when=(('holding', False),)),
        # Near 58 s gone: less than 45 s remain.
        Step(seconds=55.0),
        Step(target='b', time_above=45.0),
        Step(target='b', when=(('holding', True),)),
    ], 'start', 5.0)
    timing = estimate(plan, points, START, MOTION, duration=100.0)
    assert timing.skipped == (1, 3)
    assert timing.step_ends[1] == timing.step_ends[0], 'a skipped step takes no time'
    assert timing.cut_at is None


def test_decisions_that_cannot_work_are_reported() -> None:
    points = {'a': Pose(1.0, 1.0, 0.0)}
    plan = Plan([
        Step(target='a', when=(('holdin', True),), then=(('holding', True),)),
        Step(target='a', then=(('Bad', True),)),
        Step(seconds=1.0, retries=1),
        Step(target='a', retries=MAX_RETRIES + 1, retry_wait=-1.0, time_above=-2.0),
        Step(target='a', otherwise=Step(target='nowhere')),
        Step(target='a', otherwise=Step(target='a', retries=1)),
    ])
    found = problems(plan, points)
    assert found == [
        'étape 1 : rien ne lève ni ne baisse le drapeau « holdin »',
        'étape 2 : drapeau « Bad » mal nommé',
        'étape 3 : une attente n’est jamais bloquée',
        'étape 4 : temps restant négatif',
        f'étape 4 : entre 0 et {MAX_RETRIES} nouveaux essais',
        'étape 4 : attente avant un nouvel essai négative',
        'étape 5, sinon : lieu inconnu « nowhere »',
        'étape 6 : l’étape de remplacement ne décide rien',
    ]


def test_a_place_leaving_keeps_the_step_it_only_replaced() -> None:
    def without_b(plain: Step) -> Optional[Step]:
        return None if plain.target == 'b' else plain

    assert map_steps(DECIDED, without_b) == replace(DECIDED, otherwise=None)
    assert map_steps(Step(target='b', otherwise=Step(target='a')), without_b) is None
    renamed = map_steps(DECIDED, lambda plain: replace(plain, target=plain.target.upper()))
    assert renamed is not None and (renamed.target, renamed.otherwise) == ('A', Step(target='B'))
    assert renamed.then == DECIDED.then


def test_a_step_says_its_decisions() -> None:
    assert DECIDED.label() == (
        'Aller à a · s’il reste plus de 30 s · si pas holding · si seen · '
        'réessaie 2× si bloqué · sinon Aller à b · lève holding')


@pytest.mark.parametrize('before, after', [
    ('<Sequence>\n      <Fallback', '<Sequence>\n      <Wait seconds="17"/>\n      <Fallback'),
    ('target="a"/>', 'target="a" _skipIf="true"/>'),
    ('num_attempts="3"', 'num_attempts="7"'),
    ('</root>', '<BehaviorTree ID="Extra"><AlwaysSuccess/></BehaviorTree></root>'),
    ('<Sequence name="tour">', '<Sequence name="tour"><!-- keep this note -->'),
])
def test_partially_understood_xml_is_never_rewritten(before: str, after: str) -> None:
    text = render_tree(Plan([Step(target='a')]))
    assert before in text
    assert parse_tree(text.replace(before, after, 1)) is None


def test_xml_formatting_and_attribute_order_do_not_make_a_plan_read_only() -> None:
    text = render_tree(Plan([Step(target='a')]))
    text = text.replace('BTCPP_format="4" main_tree_to_execute="Main"',
                        'main_tree_to_execute="Main" BTCPP_format="4"')
    assert parse_tree(text.replace('  ', '    ')) is not None


def test_a_leg_through_a_quarry_is_timed_around_it() -> None:
    """The timeline follows the route navigation drives, not the straight line."""
    roads = Roads.of(load_project_config(*installed_config_paths()))
    start, beyond = Pose(0.25, 1.0, 0.0), Pose(2.70, 0.40, 0.0)
    detour = roads.waypoints(start, beyond)
    assert len(detour) > 1 and detour[-1] == beyond
    straight = leg_duration(start, beyond, MOTION)
    around = leg_duration(start, beyond, replace(MOTION, roads=roads))
    assert around > straight
    # A clear leg costs exactly what it did.
    clear = Pose(2.70, 1.0, 0.0)
    assert leg_duration(start, clear, replace(MOTION, roads=roads)) == pytest.approx(
        leg_duration(start, clear, MOTION))


def test_carrying_drives_slower_and_turns_wider() -> None:
    """ADR-047: a pump on caps the pace and widens the room routes keep."""
    config = load_project_config(*installed_config_paths())
    profile = config.robot.motion
    drive = Motion(v_max=profile['v_max'], w_max=profile['w_max'],
                   linear_accel=profile['linear_accel_max'],
                   angular_accel=profile['angular_accel_max'])
    motion = drive.on(config)
    gripper = config.robot.gripper
    assert gripper is not None and motion.carrying is not None
    # Each circuit, and the group of each row (ADR-068).
    assert motion.pumps == (*gripper.vacuums, *gripper.groups)
    assert motion.under({'vacuum_low': 0.0}) is motion
    loaded = motion.under({'vacuum_high': 1.0})
    # The caps only lower the drive profile, never raise it.
    assert (loaded.v_max, loaded.w_max, loaded.linear_accel, loaded.angular_accel) == tuple(
        min(drive, cap) for drive, cap in zip(
            (drive.v_max, drive.w_max, drive.linear_accel, drive.angular_accel),
            gripper.carrying.values))
    assert motion.roads is not None and loaded.roads is not None
    assert loaded.roads.turning == pytest.approx(config.loaded_footprint.radius)
    assert motion.roads.turning == pytest.approx(config.robot.footprint_radius)
    start, there = Pose(0.5, 1.0, 0.0), Pose(1.5, 1.0, 0.0)
    assert leg_duration(start, there, loaded) > leg_duration(start, there, motion)


def test_the_walls_plan_drives_to_its_walls_carrying() -> None:
    """Between a pump switched on and released, places are reached carrying."""
    config = load_project_config(*installed_config_paths())
    plan = parse_tree((WALLS_THEME / 'tree.xml').read_text(encoding='utf-8'))
    assert plan is not None
    sequences = {
        sequence.name: sequence for path in sorted((WALLS_THEME / 'sequences').glob('*.xml'))
        for sequence in parse_sequences(path.read_text(encoding='utf-8'), path.name)
    }
    pumps = {name: config.robot.commandable_actuators[name]
             for name in MOTION.on(config).pumps}
    places = plan_route(plan, sequences)
    loads = plan_carried(plan, sequences, pumps)
    assert len(loads) == len(places)
    reached = {place for place, loaded in zip(places, loads) if loaded}
    assert reached and all(place.startswith('wall_') for place in reached)
    assert not loads[0] and not loads[-1]

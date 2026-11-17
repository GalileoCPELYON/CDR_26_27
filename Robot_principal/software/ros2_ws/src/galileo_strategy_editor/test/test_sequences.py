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

"""The editor reads, writes, checks and times sequences as the engine plays them."""

import math
from pathlib import Path
from types import MappingProxyType

from galileo_config.configuration import (
    ActuatorConfig,
    installed_config_paths,
    load_project_config,
)
from galileo_config.geometry import Pose
from galileo_strategy_editor.motion import Motion
from galileo_strategy_editor.sequences import (
    Action,
    call_problems,
    describe,
    file_name,
    Kind,
    NEAREST_WALL,
    parse_sequences,
    perform,
    render_sequence,
    Robot,
    route,
    Sequence,
    sequence_problems,
)
from galileo_strategy_editor.theme import (
    estimate,
    parse_tree,
    Plan,
    plan_route,
    problems,
    render_tree,
    Step,
)
import pytest

WALLS_THEME = Path(__file__).resolve().parents[2] / 'galileo_strategy' / 'themes' / 'walls'
MOTION = Motion(v_max=0.4, w_max=2.0, linear_accel=0.8, angular_accel=4.0)
START = Pose(0.25, 1.0, 0.0)
PLACES = {'start': START, 'tour_a': Pose(1.0, 1.4, 0.0), 'recal': Pose(0.4, 1.0, math.pi)}
WALLS = {'recal': 'west'}
ARM = ActuatorConfig(
    feedback=True, minimum=0.0, maximum=2.0, speed=2.0, tolerance=0.05, initial='up',
    positions=MappingProxyType({'up': 1.6, 'down': 0.2}),
)
ACTUATORS = {'arm': ARM}
PICK = Sequence('Pick', ['place'], [
    Action(Kind.GO, target='{place}'),
    Action(Kind.ACTUATOR, actuator='arm', position='down', with_previous=True),
    Action(Kind.WAIT, value=0.5),
    Action(Kind.TRANSLATE, value=-0.15),
    # Written to 1e-4 rad in the file, as the walls theme writes pi.
    Action(Kind.ROTATE, value=1.5708),
    Action(Kind.RECALIBRATE, target='recal'),
], 'Pick an item up somewhere, then dock the west wall.')


def test_every_walls_sequence_is_editable_and_rewritten_unchanged() -> None:
    # The walls sequences are the editor's own output: the engine loads them in
    # its tests, so a file the editor writes is one the engine plays.
    files = sorted((WALLS_THEME / 'sequences').glob('*.xml'))
    assert files
    for path in files:
        text = path.read_text(encoding='utf-8')
        (sequence,) = parse_sequences(text, path.name)
        assert sequence.editable, path.name
        assert render_sequence(sequence) == text, path.name
        assert file_name(sequence.name) == path.name


def test_a_contact_approach_is_written_as_a_blocked_end_that_succeeds() -> None:
    actions = [
        Action(Kind.GO, target='{place}'),
        Action(Kind.CONTACT, value=0.11),
        Action(Kind.TRANSLATE, value=-0.12),
    ]
    take = Sequence('Take', ['place'], actions)
    text = render_sequence(take)
    assert ('<Fallback>\n        <Translate distance="0.11" contact="true"/>\n'
            '        <FailedBecause reason="blocked"/>\n      </Fallback>') in text
    (read,) = parse_sequences(text, 'take.xml')
    assert read.actions == actions
    assert describe(actions[1]) == 'Avancer jusqu’au contact, 11 cm au plus'
    # Another Fallback, or a contact drive left alone, stays hand-written.
    other = text.replace('reason="blocked"', 'reason="refused"')
    assert not parse_sequences(other, 'take.xml')[0].editable
    bare = text.replace('<Translate distance="-0.12"/>',
                        '<Translate distance="0.05" contact="true"/>')
    assert not parse_sequences(bare, 'take.xml')[0].editable
    # Done alone, and forward.
    together = Sequence('Take', [], [
        Action(Kind.ACTUATOR, actuator='arm', position='down'),
        Action(Kind.CONTACT, value=0.11, with_previous=True),
    ])
    assert any('se fait seule' in problem
               for problem in sequence_problems(together, PLACES, WALLS, ACTUATORS))
    # Forward or backward (the Graal's pallet into the bay), never nowhere.
    backwards = Sequence('Take', [], [Action(Kind.CONTACT, value=-0.1)])
    assert not sequence_problems(backwards, PLACES, WALLS, ACTUATORS)
    assert describe(Action(Kind.CONTACT, value=-0.1)) == 'Reculer jusqu’au contact, 10 cm au plus'
    still = Sequence('Take', [], [Action(Kind.CONTACT, value=0.0)])
    assert any('avance ou recule' in problem
               for problem in sequence_problems(still, PLACES, WALLS, ACTUATORS))


def test_a_pace_is_read_written_described_checked_and_timed() -> None:
    actions = [
        Action(Kind.GO, target='tour_a', pace='approach'),
        Action(Kind.CONTACT, value=0.11, pace='approach'),
        Action(Kind.ROTATE, value=1.5708, pace='approach'),
        Action(Kind.TRANSLATE, value=-0.12),
    ]
    take = Sequence('Take', [], actions)
    text = render_sequence(take)
    assert '<Translate distance="0.11" contact="true" pace="approach"/>' in text
    assert '<Translate distance="-0.12"/>' in text
    (read,) = parse_sequences(text, 'take.xml')
    assert read.editable and read.actions == actions
    assert describe(actions[1]) == 'Avancer jusqu’au contact, 11 cm au plus, allure approach'
    assert sequence_problems(take, PLACES, WALLS, ACTUATORS, paces={'approach'}) == []
    assert any('allure inconnue' in problem
               for problem in sequence_problems(take, PLACES, WALLS, ACTUATORS))
    # The pace slows what it caps, the timeline counts it.
    config = load_project_config(*installed_config_paths())
    motion = MOTION.on(config)
    contact = [Action(Kind.CONTACT, value=0.11)]
    fast = perform(contact, Robot(START, {}), PLACES, motion, ACTUATORS)
    slow = perform([actions[1]], Robot(START, {}), PLACES, motion, ACTUATORS)
    assert slow > fast
    assert motion.paced('approach').v_max == config.robot.paces['approach'].linear_speed
    assert motion.paced('unknown') is motion


def test_render_then_parse_gives_the_same_sequence() -> None:
    (read,) = parse_sequences(render_sequence(PICK), 'pick.xml')
    assert read.actions == PICK.actions
    assert (read.name, read.parameters, read.description) == (
        PICK.name, PICK.parameters, PICK.description)
    text = render_sequence(PICK)
    assert '<Parallel success_count="2" failure_count="1">' in text
    assert '<input_port name="place"/>' in text


def test_a_sequence_in_another_shape_is_callable_but_left_as_written() -> None:
    text = (
        '<root BTCPP_format="4"><BehaviorTree ID="Loop"><Fallback><Wait seconds="1"/>'
        '</Fallback></BehaviorTree><TreeNodesModel><SubTree ID="Loop">'
        '<input_port name="where"/></SubTree></TreeNodesModel></root>'
    )
    (loop,) = parse_sequences(text, 'loop.xml')
    assert not loop.editable and loop.parameters == ['where']
    two = parse_sequences(
        '<root><BehaviorTree ID="A"><Sequence><Wait seconds="1"/></Sequence></BehaviorTree>'
        '<BehaviorTree ID="B"><Sequence><Wait seconds="1"/></Sequence></BehaviorTree></root>',
    )
    assert [s.name for s in two] == ['A', 'B'] and not any(s.editable for s in two)
    assert parse_sequences('not xml') == []


def test_a_recalibration_without_a_place_docks_the_nearest_edge() -> None:
    nearest = Action(Kind.RECALIBRATE, target=NEAREST_WALL)
    dock = Sequence('Dock', [], [Action(Kind.GO, target='tour_a'), nearest])
    text = render_sequence(dock)
    assert '<Recalibrate/>' in text
    (read,) = parse_sequences(text, 'dock.xml')
    assert read.editable and read.actions == dock.actions
    # Nothing to check, nothing to draw: the edge is chosen in the match.
    assert sequence_problems(dock, PLACES, WALLS, ACTUATORS) == []
    assert route(dock.actions or []) == ['tour_a']
    assert describe(nearest) == 'Se recaler contre le mur le plus proche'
    # Timed to where navigation would dock among the initial stones: from
    # the middle of the west half, the west edge, its back to it (ADR-065).
    motion = MOTION.on(load_project_config(*installed_config_paths()))
    robot = Robot(Pose(0.4, 1.0, 0.0), {})
    assert perform([nearest], robot, PLACES, motion, ACTUATORS) > 0.0
    assert robot.pose.theta == pytest.approx(0.0)
    assert robot.pose.y == pytest.approx(1.0)


def test_file_names_follow_the_sequence_names() -> None:
    assert file_name('GoAndBack') == 'go_and_back.xml'
    assert file_name('Pick') == 'pick.xml'


def test_every_mistake_the_engine_would_refuse_is_reported() -> None:
    assert sequence_problems(PICK, PLACES, WALLS, ACTUATORS) == []
    broken = Sequence('Wait', ['Bad'], [
        Action(Kind.GO, target='{where}'),
        Action(Kind.TRANSLATE, value=0.1, with_previous=True),
        Action(Kind.GO, target='nowhere'),
        Action(Kind.RECALIBRATE, target='tour_a'),
        Action(Kind.ACTUATOR, actuator='arm', position='middle'),
        Action(Kind.ACTUATOR, actuator='gripper', position='up'),
        Action(Kind.WAIT, value=-1.0),
    ])
    found = sequence_problems(broken, PLACES, WALLS, ACTUATORS)
    for words in ('nom refusé', 'mal nommé', 'non déclaré', 'deux déplacements',
                  'lieu inconnu', 'ne nomme aucun mur', 'middle', 'gripper', 'négative'):
        assert any(words in problem for problem in found), (words, found)
    assert 'aucune action' in sequence_problems(Sequence('Empty'), PLACES, WALLS, {})[0]


def test_a_call_gives_a_known_place_to_each_parameter() -> None:
    assert call_problems(PICK, 'Pick', {'place': 'tour_a'}, PLACES, WALLS) == []
    assert call_problems(None, 'Ghost', {}, PLACES, WALLS)
    assert call_problems(PICK, 'Pick', {}, PLACES, WALLS)
    assert call_problems(PICK, 'Pick', {'place': 'nowhere'}, PLACES, WALLS)
    docking = Sequence('Dock', ['place'], [Action(Kind.RECALIBRATE, target='{place}')])
    assert call_problems(docking, 'Dock', {'place': 'recal'}, PLACES, WALLS) == []
    assert call_problems(docking, 'Dock', {'place': 'tour_a'}, PLACES, WALLS)


def test_a_plan_calls_sequences_and_reads_them_back() -> None:
    plan = Plan([Step(target='tour_a'), Step(sequence='Pick', places=(('place', 'tour_a'),))])
    assert parse_tree(render_tree(plan)) == plan
    assert '<SubTree ID="Pick" place="tour_a"/>' in render_tree(plan)
    points = {'tour_a': PLACES['tour_a'], 'recal': PLACES['recal']}
    assert problems(plan, points, {'Pick': PICK}, WALLS) == []
    assert problems(plan, points, {}, WALLS), 'an unknown sequence'
    assert plan_route(plan, {'Pick': PICK}) == ['start', 'tour_a', 'tour_a', 'recal', 'start']


def test_a_call_lasts_as_long_as_its_actions() -> None:
    points = {'tour_a': PLACES['tour_a'], 'recal': PLACES['recal']}
    alone = estimate(Plan([Step(target='tour_a')]), points, START, MOTION, 100.0)
    called = estimate(
        Plan([Step(target='tour_a'), Step(sequence='Pick', places=(('place', 'tour_a'),))]),
        points, START, MOTION, 100.0, {'Pick': PICK}, ACTUATORS,
    )
    pick = called.step_ends[1] - called.step_ends[0]
    # The arm lowers (0.7 s) while the robot already stands there: the group
    # lasts as long as the arm; then the wait, the moves and the docking.
    assert pick > 0.7 + 0.5 + 3.0
    assert called.step_ends[0] == pytest.approx(alone.step_ends[0])
    unknown = estimate(
        Plan([Step(sequence='Loop', places=(('where', 'tour_a'),))]),
        points, START, MOTION, 100.0,
        {'Loop': Sequence('Loop', ['where'], None)}, ACTUATORS,
    )
    assert unknown.untimed == (0,)


def test_a_flag_action_is_read_written_described_and_checked() -> None:
    raise_it = Action(Kind.FLAG, flag='holding')
    lower_it = Action(Kind.FLAG, flag='holding', raised=False)
    sequence = Sequence('Grab', ['place'], [Action(Kind.GO, target='{place}'), raise_it, lower_it])
    text = render_sequence(sequence)
    assert '<SetFlag flag="holding"/>' in text
    assert '<SetFlag flag="holding" value="false"/>' in text
    (read,) = parse_sequences(text)
    assert read.actions == sequence.actions
    assert describe(raise_it) == 'Lever le drapeau holding'
    assert describe(lower_it) == 'Baisser le drapeau holding'
    bad = Sequence('Grab', [], [Action(Kind.FLAG, flag='Holding')])
    assert sequence_problems(bad, PLACES, WALLS, ACTUATORS) == [
        'séquence Grab, action 1 : drapeau « Holding » mal nommé']


def test_a_flag_a_sequence_raises_opens_a_later_step() -> None:
    grab = Sequence('Grab', ['place'], [
        Action(Kind.GO, target='{place}'), Action(Kind.FLAG, flag='holding')])
    plan = Plan([
        Step(sequence='Grab', places=(('place', 'tour_a'),)),
        Step(target='recal', when=(('holding', True),)),
        Step(target='tour_a', when=(('holding', False),)),
    ])
    assert problems(plan, PLACES, {'Grab': grab}, WALLS) == []
    timing = estimate(plan, PLACES, START, MOTION, 100.0, {'Grab': grab})
    assert timing.skipped == (2,)


@pytest.mark.parametrize('before, after', [
    ('actuator="arm" position="down"', 'actuator="arm" position="down" _skipIf="true"'),
    ('<Sequence>', '<Sequence name="keep_this_name">'),
    ('<Sequence>', '<Sequence><!-- keep this note -->'),
    ('<input_port name="place"/>', '<input_port name="place" default="start"/>'),
    ('</root>', '<include path="extra.xml"/></root>'),
])
def test_partially_understood_sequences_stay_callable_but_read_only(
    before: str, after: str,
) -> None:
    text = render_sequence(PICK)
    assert before in text
    (read,) = parse_sequences(text.replace(before, after, 1))
    assert read.name == PICK.name
    assert read.parameters == PICK.parameters
    assert not read.editable


def test_parallel_commands_on_the_same_actuator_are_refused() -> None:
    sequence = Sequence('Conflict', actions=[
        Action(Kind.ACTUATOR, actuator='arm', position='up'),
        Action(Kind.ACTUATOR, actuator='arm', position='down', with_previous=True),
    ])
    assert any('même actionneur' in error for error in sequence_problems(
        sequence, PLACES, WALLS, ACTUATORS))


def test_stone_records_are_read_written_and_checked_against_the_map() -> None:
    record = Sequence('Stack', ['place'], [
        Action(Kind.GO, target='{place}'),
        Action(Kind.TAKE, target='{place}', value=3),
        Action(Kind.PUT, target='tower', value=1),
    ])
    text = render_sequence(record)
    assert '<TakeStones place="{place}" count="3"/>' in text
    assert '<PutStones place="tower"/>' in text
    (read,) = parse_sequences(text, 'stack.xml')
    assert read.actions == record.actions
    places = {'start': START, 'quarry': Pose(1.26, 0.5, 0.0), 'tower': Pose(0.75, 0.4, 3.14)}
    roles = {'quarry': 'quarry', 'tower': 'tower'}
    assert sequence_problems(record, places, {}, ACTUATORS, roles) == []
    assert call_problems(record, 'Stack', {'place': 'quarry'}, places, {}, roles) == []
    assert any('carrière' in problem for problem in call_problems(
        record, 'Stack', {'place': 'tower'}, places, {}, roles))
    wrong = Sequence('Wrong', [], [Action(Kind.PUT, target='quarry', value=0.5)])
    found = sequence_problems(wrong, places, {}, ACTUATORS, roles)
    assert any('tour ou un mur' in problem for problem in found)
    assert any('nombre entier' in problem for problem in found)
    # A record takes no time and drives nowhere.
    assert route(list(record.actions or [])) == ['{place}']

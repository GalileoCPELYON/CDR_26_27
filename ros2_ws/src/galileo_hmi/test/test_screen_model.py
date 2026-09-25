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

"""Tests for what the operator screen shows and allows in each state."""

from dataclasses import replace

from galileo_hmi.screen_model import (
    HAL_READY,
    Level,
    MatchAction,
    MatchInfo,
    MatchPhase,
    Phase,
    present,
    RobotState,
    SequenceState,
    Side,
)

READY = RobotState(
    hal_state=HAL_READY, session_id='session-1', pose=(0.22, 0.22, 0.0),
    bounds=(0.04, 0.04, 0.1), pose_valid=True, calibration_available=True,
)


def test_a_ready_robot_offers_the_corner_calibration_only() -> None:
    view = present(READY, SequenceState(), Side.YELLOW)
    assert view.can_calibrate
    assert not view.can_relaunch, 'nothing ran yet: the estimate is unvouched'
    assert not view.can_cancel
    assert view.can_choose_side
    assert view.level is Level.OK
    assert 'coin sud jaune' in view.headline


def test_nothing_starts_while_the_robot_is_not_ready() -> None:
    for robot in (
        RobotState(),
        replace(READY, hal_state=0),
        replace(READY, estop_active=True),
        replace(READY, calibration_available=False),
        replace(READY, pose_valid=False),
    ):
        view = present(robot, SequenceState(), Side.BLUE)
        assert not view.can_calibrate and not view.can_relaunch, robot
    assert present(RobotState(), SequenceState(), Side.BLUE).level is Level.ERROR
    assert present(replace(READY, estop_active=True), SequenceState(), Side.BLUE).estop_active


def test_a_running_sequence_can_only_be_canceled() -> None:
    running = SequenceState(
        phase=Phase.RUNNING, step=2, wall=1, contact_index=0, contact_count=2,
        session_id='session-1',
    )
    view = present(READY, running, Side.YELLOW)
    assert view.can_cancel
    assert not view.can_calibrate and not view.can_relaunch and not view.can_choose_side
    assert view.headline == 'Accostage du mur sud (1/2)'


def test_relaunch_is_offered_only_within_the_same_hal_session() -> None:
    done = SequenceState(phase=Phase.SUCCEEDED, outcome_code=1, session_id='session-1')
    assert present(READY, done, Side.YELLOW).can_relaunch
    restarted = replace(READY, session_id='session-2')
    assert not present(restarted, done, Side.YELLOW).can_relaunch
    blocked = replace(done, phase=Phase.FAILED, outcome_code=3)
    assert present(READY, blocked, Side.YELLOW).can_relaunch


def test_a_failure_that_discredits_the_pose_forbids_keeping_it() -> None:
    for code in (9, 13, 16, None):
        failed = SequenceState(phase=Phase.FAILED, outcome_code=code, session_id='session-1')
        view = present(READY, failed, Side.YELLOW)
        assert not view.can_relaunch, code
        assert view.can_calibrate, code


def test_a_failure_is_translated_into_operator_advice() -> None:
    failed = SequenceState(
        phase=Phase.FAILED, outcome_code=16, outcome_detail='SOUTH contact moved…',
        session_id='session-1',
    )
    view = present(READY, failed, Side.YELLOW)
    assert view.headline == 'Recalage incohérent (code 16)'
    assert 'reposer le robot' in view.advice and 'SOUTH contact moved' in view.advice
    unknown = present(READY, replace(failed, outcome_code=None), Side.YELLOW)
    assert unknown.headline == 'Échec'


def test_an_operator_notice_is_shown_while_waiting() -> None:
    view = present(READY, SequenceState(notice='Robot reposé près du coin bleu.'), Side.BLUE)
    assert view.advice.endswith('Robot reposé près du coin bleu.')


PREPARING = MatchInfo(MatchPhase.PREPARING, Side.BLUE, 100.0)


def test_the_side_shown_is_the_one_the_match_holds() -> None:
    view = present(replace(READY, match=PREPARING), SequenceState(), Side.YELLOW)
    assert view.side is Side.BLUE
    assert present(READY, SequenceState(), Side.YELLOW).side is None


def test_arming_is_offered_only_without_blockers() -> None:
    blocked = replace(PREPARING, blockers=('tirette absente',))
    view = present(replace(READY, match=blocked), SequenceState(), Side.BLUE)
    assert view.match_action is MatchAction.ARM and not view.match_enabled
    assert 'Pour armer : tirette absente.' in view.advice
    view = present(replace(READY, match=PREPARING), SequenceState(), Side.BLUE)
    assert view.match_text == 'Armer' and view.match_enabled


def test_an_armed_robot_is_read_only_but_the_stop() -> None:
    armed = replace(READY, match=replace(PREPARING, phase=MatchPhase.ARMED))
    view = present(armed, SequenceState(), Side.BLUE)
    assert not (view.can_calibrate or view.can_relaunch or view.can_choose_side)
    assert not view.can_reset
    assert view.headline == 'Armé'
    assert not view.match_enabled, 'a real cord starts the match, never the screen'
    sim = present(replace(armed, sim_start_cord=True), SequenceState(), Side.BLUE)
    assert sim.match_action is MatchAction.PULL_CORD and sim.match_enabled


def test_a_running_match_shows_its_time_left() -> None:
    running = replace(PREPARING, phase=MatchPhase.RUNNING, remaining=73.4)
    view = present(replace(READY, match=running), SequenceState(), Side.BLUE)
    assert view.headline == 'Match en cours : 73 s'
    assert view.match_text == 'Match : 73 s' and not view.match_enabled


def test_a_finished_match_offers_a_new_one_and_says_why() -> None:
    finished = replace(PREPARING, phase=MatchPhase.FINISHED, remaining=0.0, end_reason=2)
    view = present(replace(READY, match=finished), SequenceState(), Side.BLUE)
    assert view.headline == 'Match terminé : arrêt d’urgence'
    assert view.match_action is MatchAction.NEW_MATCH and view.match_enabled


def test_a_robot_held_by_the_match_is_not_an_alarm() -> None:
    held = replace(READY, hal_state=3, hal_detail='missing safety permits: match',
                   inhibit_causes=('match',))
    view = present(held, SequenceState(), Side.BLUE)
    assert view.status == 'Robot : immobilisé par le match' and view.level is Level.OK
    other = replace(held, inhibit_causes=('match', 'perception'))
    assert present(other, SequenceState(), Side.BLUE).level is Level.WARN


def test_the_strategy_is_chosen_while_preparing_only() -> None:
    offered = replace(READY, match=PREPARING, strategies=('demo', 'coupe'), strategy='demo')
    view = present(offered, SequenceState(), Side.BLUE)
    assert view.strategies == ('demo', 'coupe') and view.strategy == 'demo'
    assert view.can_choose_strategy
    armed = replace(offered, match=replace(PREPARING, phase=MatchPhase.ARMED))
    assert not present(armed, SequenceState(), Side.BLUE).can_choose_strategy
    assert not present(replace(offered, strategies=()), SequenceState(), Side.BLUE
                       ).can_choose_strategy


def test_the_overlay_follows_the_side_being_played() -> None:
    robot = replace(
        READY, match=PREPARING,
        yellow_places=(('start', (0.25, 1.0, 0.0)), ('pile', (1.0, 1.0, 0.0))),
        blue_places=(('start', (2.75, 1.0, 3.14)), ('pile', (2.0, 1.0, 3.14))),
        route=('pile', 'start', 'unknown'),
    )
    view = present(robot, SequenceState(), Side.YELLOW)
    assert view.overlay_places == robot.blue_places, 'the match plays blue'
    assert [name for name, _ in view.overlay_route] == ['start', 'pile', 'start']
    yellow = present(replace(robot, match=None), SequenceState(), Side.YELLOW)
    assert yellow.overlay_route[1] == ('pile', (1.0, 1.0, 0.0))

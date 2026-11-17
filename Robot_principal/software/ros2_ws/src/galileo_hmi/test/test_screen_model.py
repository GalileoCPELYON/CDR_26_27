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
    ActuatorReading,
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
    StepState,
    ToolState,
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
    assert 'coin nord jaune' in view.headline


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


def test_an_operator_notice_is_shown_apart_from_the_advice() -> None:
    view = present(READY, SequenceState(notice='Robot reposé près du coin bleu.'), Side.BLUE)
    assert view.notice == 'Robot reposé près du coin bleu.'
    assert 'reposé' not in view.advice


PREPARING = MatchInfo(MatchPhase.PREPARING, Side.BLUE, 100.0)


def test_the_side_shown_is_the_one_the_match_holds() -> None:
    view = present(replace(READY, match=PREPARING), SequenceState(), Side.YELLOW)
    assert view.side is Side.BLUE
    assert present(READY, SequenceState(), Side.YELLOW).side is None


def test_arming_is_offered_only_without_blockers() -> None:
    blocked = replace(PREPARING, blockers=('tirette absente',))
    view = present(replace(READY, match=blocked), SequenceState(), Side.BLUE)
    assert view.match_action is MatchAction.ARM and not view.match_enabled
    assert view.blockers == ('tirette absente',)
    assert view.match_headline == 'Pas encore prêt'
    view = present(replace(READY, match=PREPARING), SequenceState(), Side.BLUE)
    assert view.match_text == 'Armer' and view.match_enabled
    assert view.match_headline == 'Prêt à armer' and view.blockers == ()


def test_an_armed_robot_is_read_only_but_the_stop() -> None:
    armed = replace(READY, match=replace(PREPARING, phase=MatchPhase.ARMED))
    view = present(armed, SequenceState(), Side.BLUE)
    assert not (view.can_calibrate or view.can_relaunch or view.can_choose_side)
    assert not view.can_reset
    assert view.match_headline == 'Armé'
    assert not view.match_enabled, 'a real cord starts the match, never the screen'
    sim = present(replace(armed, sim_start_cord=True), SequenceState(), Side.BLUE)
    assert sim.match_action is MatchAction.PULL_CORD and sim.match_enabled


def test_a_running_match_shows_its_time_left() -> None:
    running = replace(PREPARING, phase=MatchPhase.RUNNING, remaining=73.4)
    view = present(replace(READY, match=running), SequenceState(), Side.BLUE)
    assert view.match_headline == '73 s'
    assert view.match_text == 'Match : 73 s' and not view.match_enabled


def test_a_finished_match_offers_a_new_one_and_says_why() -> None:
    finished = replace(PREPARING, phase=MatchPhase.FINISHED, remaining=0.0, end_reason=2)
    view = present(replace(READY, match=finished), SequenceState(), Side.BLUE)
    assert view.match_headline == 'Match terminé'
    assert 'arrêt d’urgence' in view.match_advice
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


def test_each_step_says_how_far_it_is() -> None:
    fresh = present(replace(READY, match=PREPARING), SequenceState(), Side.YELLOW)
    assert fresh.colour_step.summary == 'Bleu', 'the match holds the side'
    assert fresh.strategy_step.state is StepState.WARN, 'no strategy engine answers'
    assert fresh.calibration_step.summary == 'À faire'
    assert fresh.match_step.summary == 'Prêt à armer'
    blocked = replace(PREPARING, blockers=('tirette absente', 'pose périmée'))
    assert present(replace(READY, match=blocked), SequenceState(), Side.YELLOW
                   ).match_step.summary == '2 points à régler'
    chosen = replace(READY, strategies=('demo',), strategy='demo')
    assert present(chosen, SequenceState(), Side.YELLOW).strategy_step.summary == 'demo'
    assert present(READY, SequenceState(), Side.YELLOW).match_step.state \
        is StepState.WARN, 'without galileo_match nothing can be armed'


def test_the_calibration_step_is_done_only_while_its_session_lasts() -> None:
    done = SequenceState(phase=Phase.SUCCEEDED, outcome_code=1, session_id='session-1')
    view = present(READY, done, Side.YELLOW)
    assert view.calibrated
    assert view.calibration_step.state is StepState.DONE
    assert view.calibration_step.summary == 'Fait · ± 4.0 cm'
    restarted = present(replace(READY, session_id='session-2'), done, Side.YELLOW)
    assert not restarted.calibrated and restarted.calibration_step.summary == 'À faire'
    stale = present(replace(READY, pose_valid=False), done, Side.YELLOW)
    assert not stale.calibrated
    failed = replace(done, phase=Phase.FAILED, outcome_code=16)
    assert present(READY, failed, Side.YELLOW).calibration_step.state is StepState.WARN
    running = SequenceState(phase=Phase.RUNNING, session_id='session-1')
    assert present(READY, running, Side.YELLOW).calibration_step.summary == 'En cours…'


def test_during_the_match_its_step_shows_the_time_left() -> None:
    running = replace(PREPARING, phase=MatchPhase.RUNNING, remaining=41.6)
    view = present(replace(READY, match=running), SequenceState(), Side.BLUE)
    assert view.match_step.summary == 'En cours · 42 s'
    assert view.blockers == (), 'blockers only matter while preparing'


def test_a_played_sequence_leaves_the_calibration_to_redo_here() -> None:
    moved = SequenceState(
        phase=Phase.SUCCEEDED, outcome_code=1, session_id='session-1', robot_moved=True,
    )
    view = present(READY, moved, Side.YELLOW)
    assert not view.calibrated
    assert view.calibration_step.summary == 'À refaire'
    assert view.calibration_step.state is StepState.WARN
    assert view.can_relaunch, 'relaunching where it stands is the way back'
    assert 'Relancer ici' in view.advice


SEQUENCES = (('GoAndBack', ('place',)),)


def test_a_sequence_plays_only_while_the_match_prepares_and_nothing_else_runs() -> None:
    robot = replace(READY, match=PREPARING, sequences=SEQUENCES,
                    yellow_places=(('start', (0.25, 1.0, 0.0)),))
    view = present(robot, SequenceState(), Side.BLUE)
    assert view.can_play_sequence and view.places == ('start',)
    assert not present(replace(robot, match=None), SequenceState(), Side.BLUE).can_play_sequence
    armed = replace(robot, match=replace(PREPARING, phase=MatchPhase.ARMED))
    assert not present(armed, SequenceState(), Side.BLUE).can_play_sequence
    calibrating = SequenceState(phase=Phase.RUNNING, session_id='session-1')
    assert not present(robot, calibrating, Side.BLUE).can_play_sequence
    playing = ToolState(run_phase=Phase.RUNNING, run_name='GoAndBack')
    view = present(robot, SequenceState(), Side.BLUE, playing)
    assert not view.can_play_sequence and view.can_stop_sequence
    assert not view.can_calibrate and not view.can_choose_side, 'one thing moves at a time'
    assert view.run_level is Level.WARN


def test_a_sequence_result_is_worded_for_the_operator() -> None:
    robot = replace(READY, match=PREPARING, sequences=SEQUENCES)
    done = ToolState(
        run_phase=Phase.SUCCEEDED, run_name='GoAndBack', run_code=1, run_detail='done',
    )
    view = present(robot, SequenceState(), Side.BLUE, done)
    assert view.run_status == 'GoAndBack terminée' and view.run_level is Level.OK
    refused = ToolState(
        run_phase=Phase.FAILED, run_name='GoAndBack', run_code=3, run_detail='unknown place',
    )
    view = present(robot, SequenceState(), Side.BLUE, refused)
    assert view.run_status == 'GoAndBack refusée : unknown place'
    assert view.run_level is Level.ERROR


ARM = ActuatorReading('arm', 1.6, measured=True, moving=False)


def test_actuators_move_only_on_the_permission_of_the_hal() -> None:
    robot = replace(READY, match=PREPARING, actuators=(ARM,))
    view = present(robot, SequenceState(), Side.BLUE)
    assert view.can_move_actuators and view.actuators == (ARM,)
    for frozen, why in (
        (replace(robot, actuators=()), 'Aucune nouvelle'),
        (replace(robot, estop_active=True), 'arrêt d’urgence'),
        (replace(robot, inhibit_causes=('match',)), 'match'),
        (replace(robot, match=replace(PREPARING, phase=MatchPhase.ARMED)), 'armé'),
    ):
        view = present(frozen, SequenceState(), Side.BLUE)
        assert not view.can_move_actuators and why in view.actuator_hint, frozen


def test_an_actuator_result_says_measured_or_only_commanded() -> None:
    robot = replace(READY, match=PREPARING, actuators=(ARM,))
    reached = ToolState(move_phase=Phase.SUCCEEDED, move_actuator='arm', move_code=1,
                        move_value=0.2)
    assert present(robot, SequenceState(), Side.BLUE, reached).move_status == (
        'arm atteint, mesuré : 0.200'
    )
    blocked = ToolState(move_phase=Phase.FAILED, move_actuator='arm', move_code=4,
                        move_detail='stopped at 1.000', move_value=1.0)
    view = present(robot, SequenceState(), Side.BLUE, blocked)
    assert view.move_status == 'arm bloqué : 1.000 (stopped at 1.000)'
    assert view.move_level is Level.ERROR


def test_the_lift_homes_again_on_the_permission_of_the_hal_outside_a_sequence() -> None:
    robot = replace(READY, match=PREPARING, actuators=(ARM,))
    assert present(robot, SequenceState(), Side.BLUE).can_home_lift
    for frozen in (replace(robot, estop_active=True), replace(robot, inhibit_causes=('match',)),
                   replace(robot, match=replace(PREPARING, phase=MatchPhase.ARMED))):
        assert not present(frozen, SequenceState(), Side.BLUE).can_home_lift, frozen
    running = SequenceState(phase=Phase.RUNNING)
    assert not present(robot, running, Side.BLUE).can_home_lift
    moving = ToolState(move_phase=Phase.RUNNING, move_actuator='lift', move_home=True)
    view = present(robot, SequenceState(), Side.BLUE, moving)
    assert not view.can_home_lift and view.home_level is Level.WARN
    assert 'Ne pas toucher' in view.home_status


def test_the_lift_homing_says_how_it_ended_and_only_a_homing_does() -> None:
    robot = replace(READY, match=PREPARING, actuators=(ARM,))
    done = ToolState(move_phase=Phase.SUCCEEDED, move_actuator='lift', move_code=1,
                     move_home=True)
    view = present(robot, SequenceState(), Side.BLUE, done)
    assert view.home_status == 'Ascenseur réarmé sur son fin de course.'
    assert view.home_level is Level.OK
    refused = ToolState(move_phase=Phase.FAILED, move_actuator='lift', move_code=3,
                        move_detail='lift: leaves 0.004 to 0.016 m only with plate back at 0',
                        move_home=True)
    view = present(robot, SequenceState(), Side.BLUE, refused)
    assert view.home_status.startswith('Réarmement de l’ascenseur refusé : lift: leaves')
    assert view.home_level is Level.ERROR
    plain = ToolState(move_phase=Phase.SUCCEEDED, move_actuator='lift', move_code=1)
    assert present(robot, SequenceState(), Side.BLUE, plain).home_status == ''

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

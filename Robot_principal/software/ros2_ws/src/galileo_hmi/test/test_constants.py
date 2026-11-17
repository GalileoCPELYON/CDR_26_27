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

"""Pin the constants the screen restates to the generated interfaces."""

from galileo_hmi.screen_model import (
    END_EMERGENCY_STOP,
    ESTIMATE_KEPT,
    HAL_STATES,
    MatchPhase,
    MOVE_COMMANDED,
    MOVE_REACHED,
    MOVE_RESULTS,
    OUTCOME_ADVICE,
    OUTCOME_SUCCEEDED,
    Placement,
    RUN_RESULTS,
    RUN_SUCCEEDED,
    Side,
    STEP_DECLARE,
    STEP_DOCK,
    STEP_REACH_STAGING,
    STEP_REACH_START,
)
from galileo_interfaces.action import CalibrateStart, MoveActuator, RunSequence
from galileo_interfaces.msg import HalStatus, MatchState, MotionOutcome


def test_side_placement_and_step_values_match_calibrate_start() -> None:
    assert Side.YELLOW == CalibrateStart.Goal.SIDE_YELLOW
    assert Side.BLUE == CalibrateStart.Goal.SIDE_BLUE
    assert Placement.PLACED_AT_CORNER == CalibrateStart.Goal.PLACED_AT_CORNER
    assert Placement.KEEP_ESTIMATE == CalibrateStart.Goal.KEEP_ESTIMATE
    feedback = CalibrateStart.Feedback
    assert STEP_DECLARE == feedback.STEP_DECLARE_PLACEMENT
    assert STEP_REACH_STAGING == feedback.STEP_REACH_STAGING
    assert STEP_DOCK == feedback.STEP_DOCK
    assert STEP_REACH_START == feedback.STEP_REACH_START


def test_hal_states_match_hal_status() -> None:
    assert set(HAL_STATES) == {
        HalStatus.INITIALIZING, HalStatus.READY, HalStatus.BUSY,
        HalStatus.DEGRADED, HalStatus.ESTOPPED, HalStatus.FAULT,
    }
    assert HAL_STATES[HalStatus.READY][0] == 'Prêt'


def test_outcome_advice_keys_are_real_outcome_codes() -> None:
    codes = {
        value for name, value in vars(MotionOutcome).items()
        if name.isupper() and isinstance(value, int)
    }
    assert OUTCOME_SUCCEEDED == MotionOutcome.SUCCEEDED
    assert set(OUTCOME_ADVICE) <= codes
    assert MotionOutcome.CALIBRATION_INCONSISTENT in OUTCOME_ADVICE
    assert ESTIMATE_KEPT == {
        MotionOutcome.SUCCEEDED, MotionOutcome.CANCELED, MotionOutcome.BLOCKED,
        MotionOutcome.TIMEOUT, MotionOutcome.ESTOPPED, MotionOutcome.AUTHORITY_LOST,
    }


def test_match_phases_match_match_state() -> None:
    assert [int(phase) for phase in MatchPhase] == [
        MatchState.UNKNOWN, MatchState.PREPARING, MatchState.ARMED,
        MatchState.RUNNING, MatchState.FINISHED,
    ]
    assert END_EMERGENCY_STOP == MatchState.END_EMERGENCY_STOP


def _codes(result: type) -> dict:
    return {
        name: value for name, value in vars(result).items()
        if name.isupper() and isinstance(value, int) and name != 'UNKNOWN'
    }


def test_tool_results_match_run_sequence_and_move_actuator() -> None:
    assert RUN_SUCCEEDED == RunSequence.Result.SUCCEEDED
    assert set(RUN_RESULTS) == set(_codes(RunSequence.Result).values())
    assert (MOVE_REACHED, MOVE_COMMANDED) == (
        MoveActuator.Result.REACHED, MoveActuator.Result.COMMANDED,
    )
    assert set(MOVE_RESULTS) == set(_codes(MoveActuator.Result).values())

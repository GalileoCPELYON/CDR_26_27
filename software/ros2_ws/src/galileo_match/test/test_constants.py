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

"""Pin the constants the cycle restates to the generated interfaces."""

from galileo_interfaces.action import CalibrateStart
from galileo_interfaces.msg import MatchState, StartCord
from galileo_match.cycle import Cord, End, Side, State


def test_states_and_end_reasons_match_match_state() -> None:
    assert [int(state) for state in State] == [
        MatchState.UNKNOWN, MatchState.PREPARING, MatchState.ARMED,
        MatchState.RUNNING, MatchState.FINISHED,
    ]
    assert [int(end) for end in End] == [
        MatchState.END_NONE, MatchState.END_TIMEOUT, MatchState.END_EMERGENCY_STOP,
    ]


def test_cord_and_side_values_match_their_interfaces() -> None:
    assert [int(cord) for cord in Cord] == [
        StartCord.UNKNOWN, StartCord.INSERTED, StartCord.REMOVED,
    ]
    assert Side.YELLOW == CalibrateStart.Goal.SIDE_YELLOW
    assert Side.BLUE == CalibrateStart.Goal.SIDE_BLUE

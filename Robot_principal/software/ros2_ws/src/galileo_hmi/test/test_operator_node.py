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

"""Stopping the start sequence from the screen, without ROS or Qt."""

import threading
import time
from types import SimpleNamespace
from typing import Any, List

from galileo_config import installed_config_paths, load_project_config
from galileo_hmi.operator_node import OperatorNode
from galileo_hmi.screen_model import Phase, SequenceState, Side, ToolState
from galileo_interfaces.msg import LoadState, MatchState


class Handle:
    """Stand in for an accepted goal handle that records its cancels."""

    accepted = True

    def __init__(self) -> None:
        self.cancels = 0

    def cancel_goal_async(self) -> None:
        self.cancels += 1

    def get_result_async(self) -> Any:
        return SimpleNamespace(add_done_callback=lambda _: None)


def _node(phase: Phase) -> Any:
    """Build an operator node with only what sending and stopping use."""
    node: Any = OperatorNode.__new__(OperatorNode)
    node._lock = threading.Lock()
    node._goal = None
    node._cancel_pending = False
    node._resetting = False
    node._sequence = SequenceState(phase=phase)
    return node


def _accept(node: Any, handle: Handle) -> None:
    """Deliver the goal response the action client would."""
    done = SimpleNamespace(result=lambda: handle)
    node._on_goal_response(done)


def test_a_cancel_before_acceptance_is_applied_on_acceptance() -> None:
    node = _node(Phase.SENDING)
    node.cancel_sequence()
    handle = Handle()
    _accept(node, handle)
    assert handle.cancels == 1
    assert not node._cancel_pending


def test_an_accepted_sequence_is_not_canceled_unasked() -> None:
    node = _node(Phase.SENDING)
    handle = Handle()
    _accept(node, handle)
    assert handle.cancels == 0
    node.cancel_sequence()
    assert handle.cancels == 1


def _reply(success: bool, message: str) -> Any:
    """Stand in for a completed Trigger call."""
    response = SimpleNamespace(success=success, message=message)
    return SimpleNamespace(result=lambda: response)


def test_the_navigation_rearm_reply_is_shown() -> None:
    node = _node(Phase.IDLE)
    node._on_recovered(_reply(True, 'reconciled and idle'))
    assert node._sequence.notice == 'Navigation réarmée.'
    node._on_recovered(_reply(False, 'HAL is not idle'))
    assert node._sequence.notice == 'Réarmement de la navigation refusé : HAL is not idle'


def test_repeated_resets_start_a_single_one() -> None:
    node = _node(Phase.SENDING)
    started: List[Side] = []
    release = threading.Event()

    def finish(side: Side) -> None:
        started.append(side)
        release.wait(1.0)
        with node._lock:
            node._resetting = False

    node._finish_reset = finish
    node.reset(Side.YELLOW)
    node.reset(Side.BLUE)
    deadline = time.monotonic() + 1.0
    while not started and time.monotonic() < deadline:
        time.sleep(0.01)
    release.set()
    assert node._cancel_pending
    assert started == [Side.YELLOW]


def test_a_colour_prepares_the_whole_table_again() -> None:
    node = _node(Phase.IDLE)
    done: List[str] = []
    node._new_match, node._disarm, node._set_side = 'new_match', 'disarm', 'set_side'

    def record(what: str, answer: bool = True) -> bool:
        done.append(what)
        return answer

    node._call = lambda client, request, refusal: record(client)
    node._set_cord = lambda inserted: done.append(f'cord {inserted}')
    node._actuators_home = lambda: record('actuators')
    node._place_robot = lambda side: done.append(f'place {side.name}')
    node._load_state = LoadState.EMPTY
    # After a match: a new one, the colour, the actuators, then the hands.
    node._match = SimpleNamespace(state=MatchState.FINISHED)
    node._prepare_table(Side.BLUE)
    assert done == ['new_match', 'cord True', 'set_side', 'actuators', 'place BLUE']
    done.clear()
    node._match = SimpleNamespace(state=MatchState.ARMED)
    node._prepare_table(Side.YELLOW)
    assert done == ['disarm', 'set_side', 'actuators', 'place YELLOW']
    # A refused colour stops there: nothing moves.
    done.clear()
    node._match = SimpleNamespace(state=MatchState.PREPARING)
    node._call = lambda client, request, refusal: record(client, False)
    node._prepare_table(Side.YELLOW)
    assert done == ['set_side']


def test_the_lift_homes_again_back_to_its_initial_position() -> None:
    node = _node(Phase.IDLE)
    node._move_serial = 0
    node._tools = ToolState()
    sent: List[Any] = []

    def send_goal_async(goal: Any) -> Any:
        sent.append(goal)
        return SimpleNamespace(add_done_callback=lambda _: None)

    node._move = SimpleNamespace(server_is_ready=lambda: True, send_goal_async=send_goal_async)
    config = load_project_config(*installed_config_paths())
    node.project_config = lambda: config
    node.home_lift()
    assert config.robot.gripper is not None
    lift = config.robot.gripper.lift
    (goal,) = sent
    assert (goal.actuator, goal.position, goal.home) == (
        lift, config.robot.actuators[lift].initial, True)
    assert node._tools.move_home and node._tools.move_phase is Phase.SENDING

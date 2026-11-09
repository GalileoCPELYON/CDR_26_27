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

"""Every transition of the match cycle, without ROS (ADR-029)."""

from dataclasses import replace

from galileo_match.cycle import Cord, End, MatchCycle, Observations, Side, State
import pytest

READY = Observations(
    hal_ready=True, cord=Cord.INSERTED, cord_fresh=True, pose_valid=True,
    position_bound=0.02,
)
PULLED = replace(READY, cord=Cord.REMOVED)


def _cycle() -> MatchCycle:
    return MatchCycle(duration=100.0, max_position_bound=0.03)


def _running(start: float = 10.0) -> MatchCycle:
    cycle = _cycle()
    assert cycle.arm(READY)[0]
    cycle.update(READY, start - 1.0)
    assert cycle.update(PULLED, start)
    return cycle


def test_preparation_grants_motion_and_arming_freezes_it() -> None:
    cycle = _cycle()
    assert cycle.state is State.PREPARING and cycle.motion_allowed
    assert cycle.arm(READY) == (True, 'armed: pull the start cord to play')
    assert cycle.state is State.ARMED and not cycle.motion_allowed


@pytest.mark.parametrize('seen,blocker', [
    (replace(READY, hal_ready=False), 'HAL pas prêt'),
    (replace(READY, hal_busy=True), 'robot en mouvement'),
    (replace(READY, estop_active=True), 'arrêt d’urgence engagé'),
    (replace(READY, cord=Cord.REMOVED), 'tirette absente'),
    (replace(READY, cord_fresh=False), 'tirette : carte muette'),
    (replace(READY, pose_valid=False), 'pose périmée'),
    (replace(READY, position_bound=0.04), 'robot non recalé (± 4.0 cm > 3.0 cm)'),
    (replace(READY, position_bound=None), 'robot non recalé (± ? cm > 3.0 cm)'),
    (replace(READY, misplaced=('lift',)), 'actionneur pas en place : lift'),
])
def test_each_missing_condition_blocks_arming(seen: Observations, blocker: str) -> None:
    cycle = _cycle()
    assert cycle.blockers(seen) == [blocker]
    accepted, detail = cycle.arm(seen)
    assert not accepted and detail == blocker
    assert cycle.state is State.PREPARING


def test_only_an_observed_pull_starts_the_match() -> None:
    cycle = _cycle()
    cycle.arm(READY)
    assert not cycle.update(READY, 1.0)
    assert not cycle.update(replace(PULLED, cord_fresh=False), 2.0)
    assert not cycle.update(replace(READY, cord=Cord.UNKNOWN), 3.0)
    assert cycle.state is State.ARMED
    assert cycle.update(PULLED, 4.0)
    assert cycle.state is State.RUNNING and cycle.started_at == 4.0
    assert cycle.motion_allowed


def test_a_board_blackout_neither_starts_nor_hides_the_pull() -> None:
    cycle = _cycle()
    cycle.arm(READY)
    assert not cycle.update(replace(READY, cord=Cord.UNKNOWN, cord_fresh=False), 1.0)
    assert cycle.update(PULLED, 2.0)


def test_a_cord_already_out_when_arming_is_refused_and_never_starts() -> None:
    cycle = _cycle()
    assert not cycle.arm(PULLED)[0]
    assert not cycle.update(PULLED, 1.0)
    assert cycle.state is State.PREPARING


def test_the_match_stops_after_its_duration() -> None:
    cycle = _running(start=10.0)
    assert cycle.remaining(60.0) == pytest.approx(50.0)
    assert not cycle.update(PULLED, 109.9)
    assert cycle.update(PULLED, 110.0)
    assert cycle.state is State.FINISHED and cycle.end is End.TIMEOUT
    assert not cycle.motion_allowed and cycle.remaining(200.0) == 0.0


def test_an_emergency_stop_ends_a_running_match_only() -> None:
    armed = _cycle()
    armed.arm(READY)
    assert not armed.update(replace(READY, estop_active=True), 1.0)
    assert armed.state is State.ARMED
    running = _running()
    assert running.update(replace(PULLED, estop_active=True), 20.0)
    assert running.end is End.EMERGENCY_STOP


def test_side_changes_only_while_preparing() -> None:
    cycle = _cycle()
    assert cycle.set_side(Side.BLUE)[0] and cycle.side is Side.BLUE
    cycle.arm(READY)
    assert not cycle.set_side(Side.YELLOW)[0]
    assert cycle.side is Side.BLUE


def test_disarm_and_reset_bring_back_preparation() -> None:
    cycle = _cycle()
    assert not cycle.disarm()[0] and not cycle.reset()[0]
    cycle.arm(READY)
    assert cycle.disarm()[0] and cycle.state is State.PREPARING
    finished = _running()
    finished.update(PULLED, 1000.0)
    assert not finished.disarm()[0]
    assert finished.reset()[0]
    assert finished.state is State.PREPARING and finished.started_at is None
    assert finished.end is End.NONE and finished.blockers(READY) == []


def test_no_blockers_are_reported_outside_preparation() -> None:
    cycle = _running()
    assert cycle.blockers(replace(READY, hal_ready=False)) == []


@pytest.mark.parametrize('name', ['duration', 'max_position_bound'])
def test_nonsense_configuration_is_rejected(name: str) -> None:
    values = {'duration': 100.0, 'max_position_bound': 0.03, name: 0.0}
    with pytest.raises(ValueError):
        MatchCycle(duration=values['duration'], max_position_bound=values['max_position_bound'])

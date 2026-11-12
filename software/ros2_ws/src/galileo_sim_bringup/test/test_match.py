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

"""Gazebo acceptance of the match cycle: armed is frozen, the end freezes too."""

import os
from pathlib import Path
import sys
from typing import Any, Optional
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_hal_contract_tests import ContractProbe, wait_goal
from galileo_interfaces.action import CalibrateStart, Translate
from galileo_interfaces.msg import MatchState, MotionOutcome
from galileo_interfaces.srv import SetMatchSide, SimSetStartCord
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import home_actuators  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

# Grant renewal period plus a status publication, with margin.
PERMIT_SETTLE = 2.0
YELLOW = CalibrateStart.Goal.SIDE_YELLOW
BLUE = CalibrateStart.Goal.SIDE_BLUE


def generate_test_description() -> LaunchDescription:
    """Launch the supported simulation entry point, robot at its start pose."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={'gui': 'false', 'start_side': 'yellow'}.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


class MatchProbe(ContractProbe):
    """Contract probe that also watches and drives the match."""

    def __init__(self) -> None:
        super().__init__()
        # started_at is on the match's clock: simulated time.
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.match: Optional[MatchState] = None
        self.create_subscription(
            MatchState, 'match/state', self._on_match,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.arm = self.create_client(Trigger, 'match/arm')
        self.disarm = self.create_client(Trigger, 'match/disarm')
        self.new_match = self.create_client(Trigger, 'match/reset')
        self.set_side = self.create_client(SetMatchSide, 'match/set_side')
        self.start_cord = self.create_client(SimSetStartCord, 'sim/start_cord')

    def _on_match(self, message: MatchState) -> None:
        self.match = message

    def call(self, client: Any, request: Any) -> Any:
        assert client.wait_for_service(timeout_sec=10.0), client.srv_name
        return wait_goal(self, client.call_async(request), timeout=5.0)

    def in_state(self, state: int) -> bool:
        return self.match is not None and self.match.state == state

    def armable(self) -> bool:
        # Both views: the match's own, which decides, and the HAL status this
        # probe reads, so that what follows the arming is judged on a status
        # published after it, not on an older one still in hand.
        status = self.status
        return (self.in_state(MatchState.PREPARING) and not self.match.arm_blockers
                and status is not None and status.motion_permitted)

    def held_by_match(self) -> bool:
        status = self.status
        return (status is not None and not status.motion_permitted
                and list(status.inhibit_causes) == ['match'])

    def seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def _arm(probe: MatchProbe) -> None:
    probe.wait_for(probe.armable, PERMIT_SETTLE + 2.0, 'an armable match')
    armed = probe.call(probe.arm, Trigger.Request())
    assert armed.success, armed.message


def _side(probe: MatchProbe, side: int) -> bool:
    request = SetMatchSide.Request()
    request.side = side
    return bool(probe.call(probe.set_side, request).accepted)


def _cord(probe: MatchProbe, inserted: bool) -> None:
    request = SimSetStartCord.Request()
    request.inserted = inserted
    assert probe.call(probe.start_cord, request).accepted


def _assert_motion_refused(probe: MatchProbe) -> None:
    assert probe.translate.wait_for_server(timeout_sec=10.0)
    goal = Translate.Goal()
    goal.distance = 0.1
    handle = wait_goal(probe, probe.translate.send_goal_async(goal), timeout=5.0)
    if handle.accepted:
        result = wait_goal(probe, handle.get_result_async(), timeout=15.0).result
        assert result.outcome.code != MotionOutcome.SUCCEEDED, result.outcome.detail


def run_match() -> None:
    rclpy.init()
    probe = MatchProbe()
    try:
        # The lift homed, as the screen does before a match (ADR-069).
        home_actuators(probe, load_project_config(*installed_config_paths()))
        probe.wait_for(probe.armable, 40.0, 'an armable match')
        assert _side(probe, BLUE)
        probe.wait_for(lambda: probe.match.side == BLUE, 2.0, 'blue side')
        assert _side(probe, YELLOW)

        _arm(probe)
        probe.wait_for(lambda: probe.in_state(MatchState.ARMED), 2.0, 'armed')
        probe.wait_for(probe.held_by_match, PERMIT_SETTLE, 'motion withheld while armed')
        assert not _side(probe, BLUE), 'an armed robot must not change side'
        _assert_motion_refused(probe)

        assert probe.call(probe.disarm, Trigger.Request()).success
        probe.wait_for(
            lambda: probe.status is not None and probe.status.motion_permitted,
            PERMIT_SETTLE, 'motion granted again once disarmed',
        )
        _arm(probe)

        _cord(probe, inserted=False)
        probe.wait_for(lambda: probe.in_state(MatchState.RUNNING), 2.0, 'the start')
        probe.wait_for(
            lambda: probe.status is not None and probe.status.motion_permitted,
            PERMIT_SETTLE, 'motion granted during the match',
        )
        started = probe.match.started_at.sec + probe.match.started_at.nanosec * 1e-9
        duration = float(probe.match.duration)

        probe.wait_for(lambda: probe.in_state(MatchState.FINISHED), 4.0 * duration, 'the end')
        ended = probe.seconds()
        assert probe.match.end_reason == MatchState.END_TIMEOUT
        # Observed within one grant period of the rules duration, simulated time.
        assert duration <= ended - started <= duration + 2.0, (started, ended)
        probe.wait_for(probe.held_by_match, PERMIT_SETTLE, 'motion withheld after the end')
        _assert_motion_refused(probe)

        assert probe.call(probe.new_match, Trigger.Request()).success
        _cord(probe, inserted=True)
        probe.wait_for(lambda: probe.in_state(MatchState.PREPARING), 2.0, 'a new match')
        # The walls strategy drove a whole match: the envelope has grown, and
        # only a start sequence tightens it again (ADR-028), rerun where the
        # robot stands as the operator would.
        calibration = ActionClient(probe, CalibrateStart, 'localization/calibrate_start')
        assert calibration.wait_for_server(timeout_sec=10.0)
        again = CalibrateStart.Goal()
        again.side = YELLOW
        again.placement = CalibrateStart.Goal.KEEP_ESTIMATE
        handle = wait_goal(probe, calibration.send_goal_async(again), timeout=5.0)
        assert handle.accepted
        result = wait_goal(probe, handle.get_result_async(), timeout=90.0).result
        assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail
        probe.wait_for(
            lambda: probe.in_state(MatchState.PREPARING) and not probe.match.arm_blockers,
            PERMIT_SETTLE + 2.0, 'a new armable match',
        )
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestMatch(unittest.TestCase):
    """Arm, start on the cord, stop after the rules duration, prepare again."""

    def test_match_cycle(self) -> None:
        run_match()

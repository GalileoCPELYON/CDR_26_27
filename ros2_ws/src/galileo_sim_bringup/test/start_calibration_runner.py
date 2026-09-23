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

"""End-to-end start sequence: from near the table corner to the start pose."""

from __future__ import annotations

import math

from galileo_config import installed_config_paths, load_project_config
from galileo_config.geometry import normalize_angle
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import CalibrateStart
from galileo_interfaces.msg import MotionOutcome
import rclpy
from rclpy.action import ActionClient
from simulation_probe import assert_gazebo_spawn, SimulationProbe, true_pose


# Same mission tolerance as the waypoint routine. What remains after the last
# contact is dominated by the distance-scale error over the leg from the south
# edge back up to the start pose; the rules only require the footprint to stay
# inside the start zone, which is asserted separately on ground truth.
MISSION_TOLERANCE = 0.035
MISSION_HEADING_TOLERANCE = 0.05
SEQUENCE_TIMEOUT = 120.0


def run_start_calibration(start_side: str) -> None:
    """Trigger the start sequence on a robot spawned near its table corner."""
    config = load_project_config(*installed_config_paths())
    placement = config.field.corner_placement(start_side)
    start = config.field.start_pose(start_side)
    zone = config.field.start_zone(start_side)

    rclpy.init()
    probe = SimulationProbe(placement)
    try:
        client = ActionClient(probe, CalibrateStart, '/localization/calibrate_start')
        probe.wait_for(
            lambda: probe.true_pose is not None, 20.0, 'simulator ground truth',
        )
        assert_gazebo_spawn(placement)
        assert client.wait_for_server(timeout_sec=30.0)

        goal = CalibrateStart.Goal()
        goal.side = (
            CalibrateStart.Goal.SIDE_YELLOW if start_side == 'yellow'
            else CalibrateStart.Goal.SIDE_BLUE
        )
        handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
        assert handle.accepted, 'start calibration was rejected'
        result = wait_goal(
            probe, handle.get_result_async(), timeout=SEQUENCE_TIMEOUT,
        ).result
        assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail

        probe.wait_for(lambda: probe.true_pose is not None, 2.0, 'ground truth')
        reached = true_pose(probe)
        position_error = math.hypot(reached.x - start.x, reached.y - start.y)
        heading_error = abs(normalize_angle(reached.theta - start.theta))
        report = (
            f'start calibration [{start_side}]: {position_error:.4f} m / '
            f'{heading_error:.4f} rad; tolerance {MISSION_TOLERANCE:.4f} m / '
            f'{MISSION_HEADING_TOLERANCE:.4f} rad'
        )
        print(report, flush=True)
        assert position_error <= MISSION_TOLERANCE, report
        assert heading_error <= MISSION_HEADING_TOLERANCE, report
        outside = [
            corner for corner in config.robot.footprint_corners(reached)
            if not zone.contains(*corner)
        ]
        assert not outside, f'footprint leaves the start zone at {outside}; {report}'
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

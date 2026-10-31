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

"""End-to-end waypoint routine: the same route, with and without recalibration."""

from __future__ import annotations

import math
from typing import List, Tuple

from galileo_config import (
    installed_config_paths,
    load_project_config,
    ProjectConfig,
)
from galileo_config.geometry import normalize_angle, Pose
from galileo_config.walls import Wall
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import NavigateTo, Recalibrate
from galileo_interfaces.msg import MotionOutcome
import rclpy
from rclpy.action import ActionClient
from simulation_probe import assert_gazebo_spawn, SimulationProbe, true_pose


# The route is written for yellow and mirrored for blue by galileo_config, so
# the routine proves colour symmetry instead of restating it. It crosses the
# whole table before reaching the corner it squares against: the last long leg
# is driven on the most degraded estimate of the run, which is exactly the
# situation a match puts the robot in. The first leg runs between the centre
# quarries; the last would cross the north one, so navigation goes around its
# stones (ADR-041).
ROUTE = (
    Pose(2.70, 1.00, 0.0),
    Pose(2.70, 1.60, math.pi / 2.0),
    Pose(0.45, 1.65, math.pi),
)
FINAL_TARGET = Pose(0.40, 1.60, -math.pi / 2.0)
# Where the recalibrated run squares up, and against which edge. Two
# perpendicular contacts are needed: one wall pins one axis and the heading,
# never the coordinate along itself. Each contact is approached from its own
# staging pose rather than from the previous wall: a robot still pressed into a
# corner cannot turn without scrubbing the edge it is leaning on. The north
# contact stays west of the stones standing against that edge.
RECALIBRATION_STAGES = (
    (Wall.WEST, Pose(0.45, 1.65, math.pi)),
    (Wall.NORTH, Pose(0.35, 1.55, math.pi / 2.0)),
)

# What the mission is allowed to be wrong by at the final waypoint, measured on
# the simulator ground truth. This is a mission requirement, not a derived
# quantity: it has to leave room for the HAL to stop within its own position
# tolerance and to drift over the short leg following the last contact, while
# staying out of reach of a routine that never squares against a wall. Both
# halves of that statement are asserted below, so a value that stops being true
# fails the acceptance instead of quietly weakening it.
MISSION_TOLERANCE = 0.035
MISSION_HEADING_TOLERANCE = 0.05
# A pass that only just separates the two runs is not evidence. The corrected
# run must land comfortably inside what the uncorrected one misses by.
MIN_CORRECTION_RATIO = 2.0

NAVIGATE_TIMEOUT = 40.0
RECALIBRATE_TIMEOUT = 40.0


def _route(config: ProjectConfig, start_side: str) -> Tuple[List[Pose], Pose]:
    if start_side == 'yellow':
        return list(ROUTE), FINAL_TARGET
    return (
        [config.field.mirror(pose) for pose in ROUTE],
        config.field.mirror(FINAL_TARGET),
    )


def _stages(
    config: ProjectConfig,
    start_side: str,
) -> List[Tuple[Wall, Pose]]:
    if start_side == 'yellow':
        return list(RECALIBRATION_STAGES)
    return [
        (wall.mirrored(), config.field.mirror(staging))
        for wall, staging in RECALIBRATION_STAGES
    ]


def _navigate(
    probe: SimulationProbe,
    client: ActionClient,
    target: Pose,
    check_continuity: bool = False,
) -> None:
    start = true_pose(probe) if check_continuity else None
    if check_continuity:
        probe.drive_samples.clear()
        probe.record_drive = True
    goal = NavigateTo.Goal()
    assert probe.localization is not None
    goal.expected_session_id = probe.localization.session_id
    goal.min_correction_revision = probe.localization.correction_revision
    goal.target.x = target.x
    goal.target.y = target.y
    goal.target.theta = target.theta
    handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
    assert handle.accepted, f'navigation rejected {target}'
    result = wait_goal(
        probe,
        handle.get_result_async(),
        timeout=NAVIGATE_TIMEOUT,
    ).result
    probe.record_drive = False
    assert result.outcome.code == MotionOutcome.SUCCEEDED, (
        f'{target}: {result.outcome.detail}'
    )
    if start is not None:
        length = math.hypot(target.x - start.x, target.y - start.y)
        direction = ((target.x - start.x) / length, (target.y - start.y) / length)
        interior = [
            speed for x, y, speed in probe.drive_samples
            if 0.4 < (x - start.x) * direction[0]
            + (y - start.y) * direction[1] < length - 0.4
        ]
        assert len(interior) >= 10, 'too few interior drive samples'
        assert min(interior) > 0.02, 'robot stopped inside a straight leg'


def _square_up(probe: SimulationProbe, wall: Wall) -> None:
    goal = Recalibrate.Goal()
    goal.wall = int(wall)
    handle = wait_goal(
        probe,
        probe.recalibrate.send_goal_async(goal),
        timeout=5.0,
    )
    assert handle.accepted, f'recalibration against {wall.name} was rejected'
    result = wait_goal(
        probe,
        handle.get_result_async(),
        timeout=RECALIBRATE_TIMEOUT,
    ).result
    # The rear switches measure the contact in Gazebo too (ADR-065).
    assert result.outcome.code == MotionOutcome.CONTACT_CONFIRMED, (
        f'{wall.name}: {result.outcome.detail}'
    )
    probe.wait_for(
        lambda: probe.localization is not None
        and probe.localization.session_id == result.session_id
        and probe.localization.correction_revision >= result.correction_revision,
        2.0, 'consumer observation of the recalibration revision',
    )


def _run_routine(
    probe: SimulationProbe,
    client: ActionClient,
    route: List[Pose],
    final: Pose,
    stages: List[Tuple[Wall, Pose]],
    recalibrate: bool,
) -> Tuple[float, float]:
    """Drive the routine and return the true position and heading error."""
    for index, waypoint in enumerate(route):
        _navigate(probe, client, waypoint, check_continuity=index == 0)
    if recalibrate:
        for wall, staging in stages:
            _navigate(probe, client, staging)
            _square_up(probe, wall)
            # The next NavigateTo must obtain its own turning clearance.
    _navigate(probe, client, final)
    probe.wait_for(lambda: probe.true_pose is not None, 2.0, 'ground truth')
    reached = true_pose(probe)
    return (
        math.hypot(reached.x - final.x, reached.y - final.y),
        abs(normalize_angle(reached.theta - final.theta)),
    )


def run_waypoint_routine(start_side: str, recalibrate: bool) -> None:
    """Run one controlled routine from a fresh simulator spawn."""
    config = load_project_config(*installed_config_paths())
    start = config.field.start_pose(start_side)
    route, final = _route(config, start_side)
    stages = _stages(config, start_side)

    rclpy.init()
    probe = SimulationProbe(start)
    try:
        navigate = ActionClient(probe, NavigateTo, '/navigation/navigate_to')
        probe.wait_for(
            lambda: probe.pose is not None and probe.true_pose is not None,
            20.0,
            'public pose and simulator ground truth',
        )
        assert_gazebo_spawn(start)
        assert navigate.wait_for_server(timeout_sec=20.0)
        assert probe.recalibrate.wait_for_server(timeout_sec=10.0)

        position_error, heading_error = _run_routine(
            probe,
            navigate,
            route,
            final,
            stages,
            recalibrate=recalibrate,
        )
        report = (
            f'recalibration={recalibrate}: {position_error:.4f} m / '
            f'{heading_error:.4f} rad; '
            f'tolerance {MISSION_TOLERANCE:.4f} m / '
            f'{MISSION_HEADING_TOLERANCE:.4f} rad'
        )
        print(f'waypoint routine [{start_side}] {report}', flush=True)

        if recalibrate:
            assert position_error <= MISSION_TOLERANCE, report
            assert heading_error <= MISSION_HEADING_TOLERANCE, report
        else:
            # Each arm starts from the same configured spawn in its own Gazebo
            # process. Missing by twice the accepted corrected tolerance proves
            # a useful separation without sharing state between test arms.
            assert position_error >= MIN_CORRECTION_RATIO * MISSION_TOLERANCE, report
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

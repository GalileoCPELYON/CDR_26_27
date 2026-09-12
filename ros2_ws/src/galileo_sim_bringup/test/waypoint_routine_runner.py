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
from galileo_interfaces.action import NavigateTo, Recalibrate, Translate
from galileo_interfaces.msg import MotionOutcome
import rclpy
from rclpy.action import ActionClient
from simulation_probe import SimulationProbe, true_pose


# The route is written for yellow and mirrored for blue by galileo_config, so
# the routine proves colour symmetry instead of restating it. It crosses the
# whole table before reaching the corner it squares against: the last long leg
# is driven on the most degraded estimate of the run, which is exactly the
# situation a match puts the robot in.
ROUTE = (
    Pose(2.70, 0.40, 0.0),
    Pose(2.70, 1.65, math.pi / 2.0),
    Pose(0.45, 1.65, math.pi),
)
FINAL_TARGET = Pose(0.40, 1.60, -math.pi / 2.0)
# Where the recalibrated run squares up, and against which edge. Two
# perpendicular contacts are needed: one wall pins one axis and the heading,
# never the coordinate along itself. Each contact is approached from its own
# staging pose rather than from the previous wall: a robot still pressed into a
# corner cannot turn without scrubbing the edge it is leaning on.
RECALIBRATION_STAGES = (
    (Wall.WEST, Pose(0.45, 1.65, math.pi)),
    (Wall.NORTH, Pose(0.70, 1.55, math.pi / 2.0)),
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
# Free space left between the footprint and the wall after backing off, so the
# next in-place rotation cannot scrub the edge.
WALL_TURNING_CLEARANCE = 0.05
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


def _wall_backoff(config: ProjectConfig) -> float:
    """Return the reverse travel that frees the robot to turn again."""
    # The footprint's circumscribed radius reaches further than the bumper, so
    # a robot left touching the wall would sweep its own corner into it.
    return (
        config.robot.footprint_radius
        - config.robot.bumper_offset
        + WALL_TURNING_CLEARANCE
    )


def _navigate(probe: SimulationProbe, client: ActionClient, target: Pose) -> None:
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
    assert result.outcome.code == MotionOutcome.SUCCEEDED, (
        f'{target}: {result.outcome.detail}'
    )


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
    assert result.outcome.code == MotionOutcome.CONTACT_INFERRED, (
        f'{wall.name}: {result.outcome.detail}'
    )
    probe.wait_for(
        lambda: probe.localization is not None
        and probe.localization.session_id == result.session_id
        and probe.localization.correction_revision >= result.correction_revision,
        2.0, 'consumer observation of the recalibration revision',
    )


def _back_off(probe: SimulationProbe, distance: float) -> None:
    goal = Translate.Goal()
    goal.distance = -distance
    handle = wait_goal(probe, probe.translate.send_goal_async(goal), timeout=5.0)
    assert handle.accepted, 'backing off the wall was rejected'
    result = wait_goal(
        probe,
        handle.get_result_async(),
        timeout=RECALIBRATE_TIMEOUT,
    ).result
    assert result.outcome.code == MotionOutcome.SUCCEEDED, (
        result.outcome.detail
    )


def _run_routine(
    probe: SimulationProbe,
    client: ActionClient,
    route: List[Pose],
    final: Pose,
    stages: List[Tuple[Wall, Pose]],
    backoff: float,
    recalibrate: bool,
) -> Tuple[float, float]:
    """Drive the routine and return the true position and heading error."""
    for waypoint in route:
        _navigate(probe, client, waypoint)
    if recalibrate:
        for wall, staging in stages:
            _navigate(probe, client, staging)
            _square_up(probe, wall)
            _back_off(probe, backoff)
    _navigate(probe, client, final)
    probe.wait_for(lambda: probe.true_pose is not None, 2.0, 'ground truth')
    reached = true_pose(probe)
    return (
        math.hypot(reached.x - final.x, reached.y - final.y),
        abs(normalize_angle(reached.theta - final.theta)),
    )


def run_waypoint_routine(start_side: str) -> None:
    """Prove the routine misses its target without a wall contact, and hits it with one."""
    config = load_project_config(*installed_config_paths())
    start = config.field.start_pose(start_side)
    route, final = _route(config, start_side)
    stages = _stages(config, start_side)
    backoff = _wall_backoff(config)

    rclpy.init()
    probe = SimulationProbe(start)
    try:
        navigate = ActionClient(probe, NavigateTo, '/navigation/navigate_to')
        probe.wait_for(
            lambda: probe.pose is not None and probe.true_pose is not None,
            20.0,
            'public pose and simulator ground truth',
        )
        assert navigate.wait_for_server(timeout_sec=20.0)
        assert probe.recalibrate.wait_for_server(timeout_sec=10.0)

        # The corrected routine runs first, from the spawn pose. Running it
        # second would make it inherit the error of the uncorrected run on top
        # of its own, and a docking margin sized for one routine cannot absorb
        # two: the approach would honestly report NO_CONTACT and the test would
        # be measuring the margin instead of the recalibration.
        corrected_error, corrected_heading = _run_routine(
            probe,
            navigate,
            route,
            final,
            stages,
            backoff,
            recalibrate=True,
        )
        # The same waypoints again, this time with nothing to correct the
        # estimate, starting from the pose the corrected run just left behind.
        drifting_error, drifting_heading = _run_routine(
            probe,
            navigate,
            route,
            final,
            stages,
            backoff,
            recalibrate=False,
        )
        report = (
            f'without recalibration: {drifting_error:.4f} m / '
            f'{drifting_heading:.4f} rad; with recalibration: '
            f'{corrected_error:.4f} m / {corrected_heading:.4f} rad; '
            f'tolerance {MISSION_TOLERANCE:.4f} m / '
            f'{MISSION_HEADING_TOLERANCE:.4f} rad'
        )
        print(f'waypoint routine [{start_side}] {report}', flush=True)

        assert drifting_error > MISSION_TOLERANCE, (
            'the routine reached its target without any wall contact, so it '
            f'cannot prove recalibration is needed ({report})'
        )
        assert corrected_error <= MISSION_TOLERANCE, report
        assert corrected_heading <= MISSION_HEADING_TOLERANCE, report
        assert (
            drifting_error >= MIN_CORRECTION_RATIO * corrected_error
        ), report
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

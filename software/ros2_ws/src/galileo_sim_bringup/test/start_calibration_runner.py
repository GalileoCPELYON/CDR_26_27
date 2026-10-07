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

"""End-to-end start sequence: from a random corner placement, then rerun."""

from __future__ import annotations

import math
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config, ProjectConfig
from galileo_config.geometry import normalize_angle, Pose
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import CalibrateStart
from galileo_interfaces.msg import MatchState, MotionOutcome
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from simulation_probe import believed_pose, gazebo_model_pose, SimulationProbe, true_pose
import yaml  # type: ignore[import-untyped]


# Same mission tolerance as the waypoint routine. What remains after the last
# contact is dominated by the distance-scale error over the leg from the south
# edge back up to the start pose; the rules only require the footprint to stay
# inside the start zone, which is asserted separately on ground truth.
MISSION_TOLERANCE = 0.035
MISSION_HEADING_TOLERANCE = 0.05
SEQUENCE_TIMEOUT = 120.0
# Prefix of galileo_match's arming blocker for an envelope still too wide.
UNCALIBRATED = 'robot non recalé'
# Growth the envelope may show between the declaration and this check, the
# robot standing still meanwhile: only the gyro bias keeps adding up.
ENVELOPE_GROWTH_ALLOWANCE = 0.005
SPAWN_TIMEOUT = 20.0


def _declared_envelope(name: str) -> tuple[float, float]:
    """Read an envelope the sequence declares: at the corner, or once calibrated."""
    path = Path(
        get_package_share_directory('galileo_localization'), 'config', 'start_calibration.yaml',
    )
    with open(path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    envelope = document['/**/start_calibration']['ros__parameters'][name]
    return float(envelope['position_bound']), float(envelope['heading_bound'])


def _actual_spawn() -> Pose:
    """Read where Gazebo really put the robot: the launch draws it at random."""
    deadline = time.monotonic() + SPAWN_TIMEOUT
    while True:
        try:
            return gazebo_model_pose()
        except (AssertionError, subprocess.SubprocessError):
            if time.monotonic() >= deadline:
                raise
            time.sleep(0.5)


def _calibrate(
    probe: SimulationProbe,
    client: ActionClient,
    config: ProjectConfig,
    start_side: str,
    placement: int,
    label: str,
) -> None:
    """Run one sequence and judge where the robot really parked."""
    start = config.field.start_pose(start_side)
    zone = config.field.start_zone(start_side)
    goal = CalibrateStart.Goal()
    goal.side = (
        CalibrateStart.Goal.SIDE_YELLOW if start_side == 'yellow'
        else CalibrateStart.Goal.SIDE_BLUE
    )
    goal.placement = placement
    handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
    assert handle.accepted, f'{label}: start calibration was rejected'
    result = wait_goal(probe, handle.get_result_async(), timeout=SEQUENCE_TIMEOUT).result
    assert result.outcome.code == MotionOutcome.SUCCEEDED, (
        f'{label}: {result.outcome.detail}'
    )

    probe.wait_for(lambda: probe.true_pose is not None, 2.0, 'ground truth')
    reached = true_pose(probe)
    position_error = math.hypot(reached.x - start.x, reached.y - start.y)
    heading_error = abs(normalize_angle(reached.theta - start.theta))
    report = (
        f'start calibration [{start_side}, {label}]: {position_error:.4f} m / '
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

    # The completed sequence tightens the envelope, and it must still contain
    # the truth: a tight envelope that lies would fool every later consumer.
    position_bound, heading_bound = _declared_envelope('calibrated')
    state = probe.localization
    assert state is not None
    believed = believed_pose(probe)
    for axis, bound, error in (
        ('x', state.error_bound_x, abs(believed.x - reached.x)),
        ('y', state.error_bound_y, abs(believed.y - reached.y)),
        ('theta', state.error_bound_theta,
         abs(normalize_angle(believed.theta - reached.theta))),
    ):
        declared = heading_bound if axis == 'theta' else position_bound
        assert bound <= declared + ENVELOPE_GROWTH_ALLOWANCE, (
            f'{label}: {axis} envelope {bound:.4f} was not tightened to {declared:.4f}'
        )
        assert error <= bound, (
            f'{label}: real {axis} error {error:.4f} lies outside the {bound:.4f} envelope'
        )


def run_start_calibration(start_side: str) -> None:
    """Calibrate from a random corner placement, then rerun from the estimate."""
    config = load_project_config(*installed_config_paths())
    nominal = config.field.corner_placement(start_side)
    position_bound, heading_bound = _declared_envelope('placement')

    spawn = _actual_spawn()
    assert abs(spawn.x - nominal.x) <= position_bound + 0.005, (spawn, nominal)
    assert abs(spawn.y - nominal.y) <= position_bound + 0.005, (spawn, nominal)
    assert abs(normalize_angle(spawn.theta - nominal.theta)) <= heading_bound + 0.005, (
        spawn, nominal,
    )

    rclpy.init()
    # Ground truth is anchored on where Gazebo really spawned the robot, which
    # the sequence only knows to within the declared envelope.
    probe = SimulationProbe(spawn)
    try:
        client = ActionClient(probe, CalibrateStart, '/localization/calibrate_start')
        probe.wait_for(
            lambda: probe.true_pose is not None, 20.0, 'simulator ground truth',
        )
        assert client.wait_for_server(timeout_sec=30.0)

        # The match judges "calibrated" on the published envelope alone
        # (ADR-029): a hand placement must not be armable, a completed
        # sequence must be.
        match: list = []
        probe.create_subscription(
            MatchState, 'match/state', match.append,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        def uncalibrated() -> bool:
            return bool(match) and any(
                blocker.startswith(UNCALIBRATED) for blocker in match[-1].arm_blockers
            )

        probe.wait_for(uncalibrated, 10.0, 'the match refusing an uncalibrated robot')

        unspecified = CalibrateStart.Goal()
        unspecified.side = CalibrateStart.Goal.SIDE_YELLOW
        refused = wait_goal(probe, client.send_goal_async(unspecified), timeout=5.0)
        assert not refused.accepted, 'an unset placement must never be guessed'

        _calibrate(
            probe, client, config, start_side,
            CalibrateStart.Goal.PLACED_AT_CORNER, 'from the corner',
        )
        probe.wait_for(lambda: not uncalibrated(), 2.0, 'the match accepting it calibrated')
        # Nobody touched the robot: the rerun keeps the estimate, docks both
        # edges again from the start zone and parks back at the start pose.
        _calibrate(
            probe, client, config, start_side,
            CalibrateStart.Goal.KEEP_ESTIMATE, 'rerun',
        )
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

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

"""Behavioral tests for the simulated odometry error model."""

import math

from galileo_config.geometry import Pose
from galileo_hal_sim.odometry import DriftingOdometry, OdometryErrorModel
import pytest


def error_model(**overrides: float) -> OdometryErrorModel:
    """Create an explicit test fixture independent from production YAML."""
    values = {'distance_scale': 1.0, 'heading_drift_rate': 0.0}
    values.update(overrides)
    return OdometryErrorModel(**values)


def test_estimate_starts_at_the_odom_origin() -> None:
    odometry = DriftingOdometry(error_model())

    sample = odometry.update(Pose(4.0, -2.0, 0.4), elapsed=0.02)

    assert sample.pose == Pose(0.0, 0.0, 0.0)


def test_estimate_is_independent_of_the_simulator_origin() -> None:
    """Only increments are integrated, so the raw frame never leaks in."""
    odometry = DriftingOdometry(error_model())
    odometry.update(Pose(4.0, -2.0, 0.0), elapsed=0.02)

    sample = odometry.update(Pose(4.5, -2.0, 0.0), elapsed=0.02)

    assert sample.pose.x == pytest.approx(0.5)
    assert sample.pose.y == pytest.approx(0.0)


def test_perfect_sensors_reproduce_the_travelled_distance() -> None:
    odometry = DriftingOdometry(error_model())
    odometry.update(Pose(1.0, 1.0, 0.0), elapsed=0.02)

    sample = odometry.update(Pose(1.25, 1.0, 0.0), elapsed=0.02)

    assert sample.pose.x == pytest.approx(0.25)
    assert sample.linear == pytest.approx(12.5)
    assert sample.displacement == pytest.approx((0.25, 0.0))


def test_scale_error_makes_the_robot_believe_it_travelled_further() -> None:
    odometry = DriftingOdometry(error_model(distance_scale=1.02))
    odometry.update(Pose(1.0, 1.0, 0.0), elapsed=0.02)

    sample = odometry.update(Pose(2.0, 1.0, 0.0), elapsed=0.02)

    assert sample.pose.x == pytest.approx(1.02)


def test_gyro_bias_accumulates_even_while_standing_still() -> None:
    odometry = DriftingOdometry(error_model(heading_drift_rate=0.1))
    still = Pose(1.0, 1.0, 0.0)
    odometry.update(still, elapsed=1.0)

    sample = odometry.update(still, elapsed=1.0)

    assert sample.pose.theta == pytest.approx(0.1)
    assert sample.pose.x == pytest.approx(0.0)


def test_heading_error_deflects_later_translations() -> None:
    """A wrong heading turns honest distance into a wrong table position."""
    odometry = DriftingOdometry(error_model(heading_drift_rate=math.pi / 2.0))
    odometry.update(Pose(0.0, 0.0, 0.0), elapsed=1.0)
    odometry.update(Pose(0.0, 0.0, 0.0), elapsed=1.0)

    sample = odometry.update(Pose(1.0, 0.0, 0.0), elapsed=0.001)

    assert sample.pose.x == pytest.approx(0.0, abs=1e-9)
    assert sample.pose.y == pytest.approx(1.0, abs=1e-9)
    assert sample.displacement == pytest.approx((0.0, 1.0), abs=1e-9)


def test_lateral_motion_still_counts_towards_uncertainty() -> None:
    odometry = DriftingOdometry(error_model())
    odometry.update(Pose(0.0, 0.0, 0.0), elapsed=1.0)

    sample = odometry.update(Pose(0.0, 0.4, 0.0), elapsed=1.0)

    assert sample.linear == pytest.approx(0.0)
    assert math.hypot(*sample.displacement) == pytest.approx(0.4)


def test_repeated_timestamp_cannot_advance_the_estimate() -> None:
    odometry = DriftingOdometry(error_model(heading_drift_rate=0.1))
    odometry.update(Pose(1.0, 1.0, 0.0), elapsed=0.02)

    sample = odometry.update(Pose(1.5, 1.0, 0.0), elapsed=0.0)

    assert sample.pose == Pose(0.0, 0.0, 0.0)
    assert sample.linear == 0.0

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

"""The emulated board's estimate: ingestion, declaration and wall contact."""

import math

from builtin_interfaces.msg import Time
from galileo_config.geometry import compose_pose, Pose
from galileo_config.walls import Wall, wall_contact
from galileo_hal_sim.estimator import declared_map_from_odom, SimEstimator
from galileo_hal_sim.odometry import OdometryErrorModel
import pytest

START = Pose(0.4, 1.0, math.pi)


def _estimator(scale: float = 1.0) -> SimEstimator:
    return SimEstimator(OdometryErrorModel(scale, 0.0), START, (0.01, 0.02))


def _stamp(seconds: float) -> Time:
    return Time(sec=int(seconds), nanosec=int(round((seconds % 1.0) * 1e9)))


def test_nothing_is_estimated_before_the_first_sample() -> None:
    estimator = _estimator()
    assert estimator.snapshot() is None
    assert estimator.declare(START, (0.0, 0.0, 0.0)) is None


def test_the_estimate_boots_at_the_start_pose_with_its_envelope() -> None:
    estimator = _estimator()
    assert estimator.ingest(Pose(5.0, 5.0, 0.0), _stamp(1.0), 10.0)
    estimate = estimator.snapshot()
    assert estimate is not None
    assert estimate.pose == START and estimate.odom_pose == Pose(0.0, 0.0, 0.0)
    assert estimate.bounds == (0.01, 0.01, 0.02)
    assert (estimate.revision, estimate.last_contact_wall) == (0, -1)


def test_duplicate_and_reordered_samples_never_refresh_the_estimate() -> None:
    estimator = _estimator()
    assert estimator.ingest(Pose(0.0, 0.0, 0.0), _stamp(1.0), 10.0)
    assert not estimator.ingest(Pose(0.1, 0.0, 0.0), _stamp(1.0), 11.0)
    assert not estimator.ingest(Pose(0.1, 0.0, 0.0), _stamp(0.99), 12.0)
    estimate = estimator.snapshot()
    assert estimate is not None
    assert estimate.received == 10.0 and estimate.odom_pose == Pose(0.0, 0.0, 0.0)
    assert estimator.last_seconds == 1.0


def test_declaration_rewrites_only_the_table_correction() -> None:
    """The current local estimate composes exactly into the declared pose."""
    odom_from_base = Pose(0.4, -0.2, 0.7)
    declared = Pose(0.125, 0.86, 0.0)
    correction = declared_map_from_odom(declared, odom_from_base)
    result = compose_pose(correction, odom_from_base)
    assert (result.x, result.y, result.theta) == pytest.approx(
        (declared.x, declared.y, declared.theta), abs=1e-12,
    )


def test_a_declaration_sets_the_envelope_and_forgets_the_contact() -> None:
    estimator = _estimator()
    estimator.ingest(Pose(0.0, 0.0, 0.0), _stamp(1.0), 10.0)
    estimator.ingest(Pose(0.2, 0.0, 0.0), _stamp(2.0), 11.0)
    estimator.apply_contact(wall_contact(3.0, 2.0, Wall.WEST, 0.125), int(Wall.WEST))
    revision = estimator.declare(Pose(1.0, 1.5, 0.3), (0.02, 0.03, 0.05))
    estimate = estimator.snapshot()
    assert estimate is not None and revision == estimate.revision == 2
    assert (estimate.pose.x, estimate.pose.y, estimate.pose.theta) == pytest.approx(
        (1.0, 1.5, 0.3), abs=1e-12,
    )
    assert estimate.bounds == (0.02, 0.03, 0.05)
    assert estimate.last_contact_wall == -1 and estimate.last_contact_stamp is None
    # The local estimate is never rewritten (ADR-012).
    local = estimate.odom_pose
    assert (local.x, local.y, local.theta) == pytest.approx((0.2, 0.0, 0.0))


def test_a_contact_corrects_the_constrained_axis_and_retains_the_envelope() -> None:
    estimator = _estimator(scale=1.05)
    estimator.ingest(Pose(0.0, 0.0, 0.0), _stamp(1.0), 10.0)
    estimator.ingest(Pose(0.2, 0.0, 0.0), _stamp(2.0), 11.0)
    before = estimator.snapshot()
    assert before is not None
    contact = wall_contact(3.0, 2.0, Wall.WEST, 0.125)
    revision, corrected = estimator.apply_contact(contact, int(Wall.WEST))
    after = estimator.snapshot()
    assert after is not None and revision == after.revision == 1
    assert after.pose.x == pytest.approx(contact.coordinate)
    assert after.pose.y == pytest.approx(before.pose.y), 'the contact says nothing along the wall'
    assert corrected == after.pose
    assert after.last_contact_wall == int(Wall.WEST)
    assert after.last_contact_stamp == _stamp(2.0)
    # A stall is no independent observation: the envelope may only grow.
    assert all(a >= b for a, b in zip(after.bounds, before.bounds))

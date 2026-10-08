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

"""The emulated board's estimate: drifting odometry under one table correction."""

from __future__ import annotations

import threading
from typing import Optional, Tuple

from builtin_interfaces.msg import Time
from galileo_config.geometry import compose_pose, inverse_pose, Pose
from galileo_config.walls import WallContact
from galileo_hal_core.backend import Estimate
from galileo_hal_sim.odometry import DriftingOdometry, OdometryErrorModel, OdometrySample
from galileo_hal_sim.recalibration import corrected_map_from_odom
from galileo_hal_sim.uncertainty import ErrorBounds


def stamp_seconds(stamp: Time) -> float:
    """Return a ROS time stamp in seconds."""
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def declared_map_from_odom(pose: Pose, odom_from_base: Pose) -> Pose:
    """Return the table correction that makes the current estimate ``pose``."""
    # Like a wall contact, a declaration lands entirely in map -> odom, so the
    # continuous odom -> base_footprint estimate is never rewritten (ADR-012).
    return compose_pose(pose, inverse_pose(odom_from_base))


class SimEstimator:
    """
    Hold what the G473 will: continuous estimate, correction, revision, envelope.

    The whole table correction lives in ``map_from_odom``. It starts as the
    configured starting pose and only ever moves through a wall contact or a
    declaration, so odom -> base_footprint stays continuous (ADR-012, ADR-020).
    """

    def __init__(
        self,
        model: OdometryErrorModel,
        start: Pose,
        start_bounds: Tuple[float, float],
    ) -> None:
        self._lock = threading.Lock()
        # The simulated error is exactly this deterministic model, so small
        # margins suffice; test_uncertainty.py checks the envelope contains it.
        self._error_profile = {
            'distance_fraction': abs(model.distance_scale - 1.0) + 0.002,
            'heading_rate': abs(model.heading_drift_rate) + 0.0001,
        }
        self._local_bounds = ErrorBounds(**self._error_profile)
        self._map_bounds = ErrorBounds(
            x=start_bounds[0], y=start_bounds[0], theta=start_bounds[1],
            **self._error_profile,
        )
        self._map_from_odom = start
        self._odometry = DriftingOdometry(model)
        self._sample: Optional[OdometrySample] = None
        self._stamp: Optional[Time] = None
        self._seconds: Optional[float] = None
        self._received = 0.0
        self._revision = 0
        self._contact_wall = -1
        self._contact_stamp: Optional[Time] = None

    @property
    def last_seconds(self) -> Optional[float]:
        """Return the measurement time of the latest sample integrated."""
        with self._lock:
            return self._seconds

    def ingest(self, truth: Pose, stamp: Time, received: float) -> bool:
        """Integrate one ground-truth sample; False for a duplicate or reordered one."""
        seconds = stamp_seconds(stamp)
        with self._lock:
            previous = self._seconds
            # Duplicates and reordering never renew measurement freshness or
            # move the integration baseline.
            if previous is not None and seconds <= previous:
                return False
            elapsed = seconds - previous if previous is not None else 0.0
            sample = self._odometry.update(truth, elapsed)
            self._seconds = seconds
            self._sample = sample
            self._stamp = stamp
            self._received = received
            # Norms of odometry-frame displacements equal their table-frame
            # norms: one rigid correction separates the two frames.
            self._local_bounds.advance(*sample.displacement, elapsed)
            self._map_bounds.advance(*sample.displacement, elapsed)
            return True

    def snapshot(self) -> Optional[Estimate]:
        """Return pose, correction, revision and envelope of the same instant."""
        with self._lock:
            if self._sample is None or self._stamp is None:
                return None
            return Estimate(
                stamp=self._stamp,
                received=self._received,
                odom_pose=self._sample.pose,
                linear=self._sample.linear,
                angular=self._sample.angular,
                map_from_odom=self._map_from_odom,
                revision=self._revision,
                bounds=(self._map_bounds.x, self._map_bounds.y, self._map_bounds.theta),
                covariance=tuple(self._local_bounds.covariance()),
                last_contact_wall=self._contact_wall,
                last_contact_stamp=self._contact_stamp,
            )

    def declare(self, pose: Pose, bounds: Tuple[float, float, float]) -> Optional[int]:
        """Replace the table correction; return the new revision, or None."""
        with self._lock:
            if self._sample is None:
                return None
            self._map_from_odom = declared_map_from_odom(pose, self._sample.pose)
            # A declaration is not a measurement: the envelope is exactly what
            # the operator vouches for, and no wall contact is remembered.
            self._map_bounds = ErrorBounds(
                x=bounds[0], y=bounds[1], theta=bounds[2], **self._error_profile,
            )
            self._contact_wall = -1
            self._contact_stamp = None
            self._revision += 1
            return self._revision

    def apply_contact(self, contact: WallContact, wall: int) -> Tuple[int, Pose]:
        """Move the whole contact correction into map -> odom; return revision and pose."""
        with self._lock:
            if self._sample is None:
                raise RuntimeError('odometry is required to correct the pose')
            before = compose_pose(self._map_from_odom, self._sample.pose)
            self._map_from_odom = corrected_map_from_odom(
                self._map_from_odom, self._sample.pose, contact,
            )
            corrected = compose_pose(self._map_from_odom, self._sample.pose)
            # A stall is not an independent observation. Recentring the pose
            # must retain every location admitted before the inference.
            self._map_bounds.recenter(before, corrected)
            self._contact_wall = wall
            self._contact_stamp = self._stamp
            self._revision += 1
            return self._revision, corrected

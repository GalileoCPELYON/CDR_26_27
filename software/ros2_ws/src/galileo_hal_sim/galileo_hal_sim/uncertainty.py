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

"""Conservative planar error envelopes for the provisional sensor model."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List

from galileo_config.geometry import normalize_angle, Pose


# Beyond this heading envelope the small-angle expansion below is no longer
# worth trusting; the path-length bound, valid at any angle, takes over.
SMALL_ANGLE = 0.3


@dataclass
class ErrorBounds:
    """
    Explicit bounds; these are not calibrated probabilistic confidence.

    Both modelled errors are systematic: a wheel scale wrong by a fixed factor
    and a gyro bias constant over a match. Their effect then depends on where
    the robot went more than on how far it drove, and an out-and-back run
    largely cancels. Since the envelope was last set, with D the displacement,
    M the displacement weighted by the time it happened, theta0 the heading
    envelope then, f the scale bound and b the bias bound, a step dp moved the
    estimate by (s R(delta) - I) dp with delta = delta0 + b t, so the position
    error grows by at most

        (theta0 + f) |D| + b |M| + (higher-order and slip terms) * path.

    The path-length bound, which assumes every error adds up, is always valid
    too; the tighter of the two is published.
    """

    x: float = 0.01
    y: float = 0.01
    theta: float = 0.01
    # Bound on |scale - 1| of the distance sensor.
    distance_fraction: float = 0.03
    # Bound on the gyro bias, rad/s.
    heading_rate: float = 0.003
    # Non-systematic distance error per metre travelled (wheel slip).
    slip_fraction: float = 0.002
    _base_x: float = field(init=False, default=0.0)
    _base_y: float = field(init=False, default=0.0)
    _base_theta: float = field(init=False, default=0.0)
    _elapsed: float = field(init=False, default=0.0)
    _path: float = field(init=False, default=0.0)
    _path_bound: float = field(init=False, default=0.0)
    _displacement: List[float] = field(init=False, default_factory=lambda: [0.0, 0.0])
    _weighted: List[float] = field(init=False, default_factory=lambda: [0.0, 0.0])

    def __post_init__(self) -> None:
        self._rebase(self.x, self.y, self.theta)

    def advance(self, dx: float, dy: float, elapsed: float) -> None:
        """Account for one estimate displacement and the time it took."""
        self._elapsed += max(0.0, elapsed)
        self.theta = min(math.pi, self._base_theta + self.heading_rate * self._elapsed)
        f, theta = self.distance_fraction, self.theta
        step = math.hypot(dx, dy)
        self._path += step
        self._path_bound += step * (f + min(2.0, theta) * (1.0 + f))
        self._displacement[0] += dx
        self._displacement[1] += dy
        self._weighted[0] += self._elapsed * dx
        self._weighted[1] += self._elapsed * dy
        growth = self._path_bound
        if theta <= SMALL_ANGLE:
            # D and M are measured by the erring sensor itself; the last
            # product bounds what that costs.
            per_metre = (
                self.slip_fraction + f * theta + theta ** 2 / 2.0 + theta ** 3 / 6.0
                + (self._base_theta + f + self.heading_rate * self._elapsed) * (f + theta)
            )
            systematic = (
                (self._base_theta + f) * math.hypot(*self._displacement)
                + self.heading_rate * math.hypot(*self._weighted)
                + per_metre * self._path
            )
            growth = min(growth, systematic)
        self.x = self._base_x + growth
        self.y = self._base_y + growth

    def recenter(self, before: Pose, after: Pose) -> None:
        """Retain every prior possible position after a sensorless inference."""
        self._rebase(
            self.x + abs(after.x - before.x),
            self.y + abs(after.y - before.y),
            min(math.pi, self.theta + abs(normalize_angle(after.theta - before.theta))),
        )

    def covariance(self) -> List[float]:
        """Return a conservative diagonal envelope, not an EKF covariance."""
        result = [0.0] * 36
        result[0] = self.x ** 2
        result[7] = self.y ** 2
        result[35] = self.theta ** 2
        # Unobserved out-of-plane states must not advertise perfect certainty.
        for index in (14, 21, 28):
            result[index] = 1e6
        return result

    def _rebase(self, x: float, y: float, theta: float) -> None:
        """Start accumulating again from a newly set envelope."""
        self.x, self.y, self.theta = x, y, theta
        self._base_x, self._base_y, self._base_theta = x, y, theta
        self._elapsed = self._path = self._path_bound = 0.0
        self._displacement = [0.0, 0.0]
        self._weighted = [0.0, 0.0]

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

from dataclasses import dataclass
import math
from typing import List

from galileo_config.geometry import normalize_angle, Pose


@dataclass
class ErrorBounds:
    """Explicit bounds; these are not calibrated probabilistic confidence."""

    x: float = 0.01
    y: float = 0.01
    theta: float = 0.01
    distance_fraction: float = 0.03
    heading_rate: float = 0.003

    def advance(self, distance: float, elapsed: float) -> None:
        """Account for wheel scale and heading error during planar travel."""
        self.theta = min(math.pi, self.theta + self.heading_rate * max(0.0, elapsed))
        growth = abs(distance) * (
            self.distance_fraction + min(2.0, self.theta) * (1.0 + self.distance_fraction)
        )
        self.x += growth
        self.y += growth

    def recenter(self, before: Pose, after: Pose) -> None:
        """Retain every prior possible position after a sensorless inference."""
        self.x += abs(after.x - before.x)
        self.y += abs(after.y - before.y)
        self.theta = min(
            math.pi, self.theta + abs(normalize_angle(after.theta - before.theta)),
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

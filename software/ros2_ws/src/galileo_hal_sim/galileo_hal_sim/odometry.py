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

"""Simulated odometry carrying the error a real robot actually accumulates."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

from galileo_config.geometry import compose_pose, inverse_pose, Pose


@dataclass(frozen=True)
class OdometryErrorModel:
    """Deterministic sensor error, so an acceptance run stays reproducible."""

    distance_scale: float
    heading_drift_rate: float


@dataclass(frozen=True)
class OdometrySample:
    """Continuous local estimate and the body velocity it was measured with."""

    pose: Pose
    linear: float
    angular: float
    # Change of the estimate in the odometry frame: the error envelope needs
    # its direction, not only its length, to let systematic errors cancel.
    displacement: Tuple[float, float]


class DriftingOdometry:
    """Integrate motion increments the way scaled wheels and a biased gyro do."""

    def __init__(self, model: OdometryErrorModel) -> None:
        self._model = model
        self._estimate = Pose(0.0, 0.0, 0.0)
        self._previous_truth: Optional[Pose] = None

    def update(self, truth: Pose, elapsed: float) -> OdometrySample:
        """Fold one ground-truth sample into the estimate."""
        previous = self._previous_truth
        if previous is None:
            self._previous_truth = truth
            return OdometrySample(self._estimate, 0.0, 0.0, (0.0, 0.0))
        if elapsed <= 0.0:
            return OdometrySample(self._estimate, 0.0, 0.0, (0.0, 0.0))
        self._previous_truth = truth
        step = compose_pose(inverse_pose(previous), truth)
        measured = Pose(
            x=step.x * self._model.distance_scale,
            y=step.y * self._model.distance_scale,
            theta=step.theta + self._model.heading_drift_rate * elapsed,
        )
        before = self._estimate
        self._estimate = compose_pose(before, measured)
        return OdometrySample(
            pose=self._estimate,
            linear=measured.x / elapsed,
            angular=measured.theta / elapsed,
            displacement=(self._estimate.x - before.x, self._estimate.y - before.y),
        )

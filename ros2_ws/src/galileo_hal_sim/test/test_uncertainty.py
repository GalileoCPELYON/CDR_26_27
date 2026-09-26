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

"""The published envelope must contain the real error of the drifting odometry."""

import math
import random
from typing import Iterator, List, Tuple

from galileo_config.geometry import compose_pose, inverse_pose, normalize_angle, Pose
from galileo_hal_sim.odometry import DriftingOdometry, OdometryErrorModel
from galileo_hal_sim.uncertainty import ErrorBounds
import pytest

PERIOD = 0.02
SPEED = 0.3
TURN_RATE = 1.5
# Controls are (linear m/s, angular rad/s, duration s).
Control = Tuple[float, float, float]


def _leg(distance: float) -> Control:
    return (math.copysign(SPEED, distance), 0.0, abs(distance) / SPEED)


def _turn(angle: float) -> Control:
    return (0.0, math.copysign(TURN_RATE, angle), abs(angle) / TURN_RATE)


def _round_trips(count: int) -> List[Control]:
    trip = [_leg(2.4), _turn(math.pi), _leg(2.4), _turn(math.pi)]
    return trip * count


def _square() -> List[Control]:
    return [_leg(1.2), _turn(math.pi / 2.0)] * 8


def _random(seed: int) -> List[Control]:
    draw = random.Random(seed)
    controls: List[Control] = []
    for _ in range(12):
        controls.append(_turn(draw.uniform(-math.pi, math.pi)))
        controls.append(_leg(draw.uniform(-1.5, 1.5)))
        if draw.random() < 0.3:
            controls.append((0.0, 0.0, draw.uniform(0.5, 4.0)))
    return controls


def _samples(controls: List[Control]) -> Iterator[Pose]:
    truth = Pose(1.5, 1.0, 0.0)
    yield truth
    for linear, angular, duration in controls:
        for _ in range(max(1, round(duration / PERIOD))):
            theta = truth.theta + angular * PERIOD / 2.0
            truth = Pose(
                truth.x + linear * PERIOD * math.cos(theta),
                truth.y + linear * PERIOD * math.sin(theta),
                normalize_angle(truth.theta + angular * PERIOD),
            )
            yield truth


def _profile(model: OdometryErrorModel) -> dict:
    # Same margins as the simulation HAL applies to its own error model.
    return {
        'distance_fraction': abs(model.distance_scale - 1.0) + 0.002,
        'heading_rate': abs(model.heading_drift_rate) + 0.0001,
    }


def _worst_margin(
    model: OdometryErrorModel, controls: List[Control], recenter_every: int = 0,
) -> Tuple[float, ErrorBounds]:
    """Return the smallest envelope-minus-error seen, negative if violated."""
    odometry = DriftingOdometry(model)
    samples = _samples(controls)
    truth = next(samples)
    odom = odometry.update(truth, PERIOD).pose
    # Declared a little off, inside the declared envelope, as a hand placement is.
    declared = Pose(truth.x + 0.015, truth.y - 0.015, truth.theta + 0.015)
    bounds = ErrorBounds(x=0.02, y=0.02, theta=0.02, **_profile(model))
    map_from_odom = compose_pose(declared, inverse_pose(odom))
    worst = math.inf
    for index, truth in enumerate(samples, start=1):
        sample = odometry.update(truth, PERIOD)
        bounds.advance(*sample.displacement, PERIOD)
        believed = compose_pose(map_from_odom, sample.pose)
        if recenter_every and index % recenter_every == 0:
            # An inferred contact moves the estimate most of the way to truth.
            corrected = Pose(
                (believed.x + 3.0 * truth.x) / 4.0,
                (believed.y + 3.0 * truth.y) / 4.0,
                believed.theta + normalize_angle(truth.theta - believed.theta) * 0.75,
            )
            bounds.recenter(believed, corrected)
            map_from_odom = compose_pose(corrected, inverse_pose(sample.pose))
            believed = corrected
        worst = min(
            worst,
            bounds.x - abs(believed.x - truth.x),
            bounds.y - abs(believed.y - truth.y),
            bounds.theta - abs(normalize_angle(believed.theta - truth.theta)),
        )
    return worst, bounds


MODELS = [
    OdometryErrorModel(distance_scale=scale, heading_drift_rate=drift)
    for scale in (1.005, 0.995, 1.02, 0.98)
    for drift in (0.0005, -0.0005, 0.002, -0.002)
]
PATHS = {
    'round_trips': _round_trips(2),
    'square': _square(),
    **{f'random_{seed}': _random(seed) for seed in range(6)},
}


@pytest.mark.parametrize('model', MODELS)
@pytest.mark.parametrize('path', sorted(PATHS))
def test_the_envelope_contains_the_real_error(model: OdometryErrorModel, path: str) -> None:
    worst, _ = _worst_margin(model, PATHS[path])
    assert worst >= 0.0, f'real error exceeded the envelope by {-worst:.4f}'


@pytest.mark.parametrize('model', MODELS)
def test_inferred_contacts_keep_the_error_inside(model: OdometryErrorModel) -> None:
    worst, _ = _worst_margin(model, _random(42), recenter_every=400)
    assert worst >= 0.0, f'real error exceeded the envelope by {-worst:.4f}'


def test_out_and_back_runs_no_longer_add_up() -> None:
    """Two round trips of the table: about ten centimetres, not half a metre."""
    model = OdometryErrorModel(distance_scale=1.005, heading_drift_rate=0.0005)
    _, bounds = _worst_margin(model, _round_trips(2))
    assert bounds.x < 0.15 and bounds.y < 0.15
    assert bounds.theta < 0.05


def test_a_wide_heading_envelope_falls_back_to_the_path_bound() -> None:
    bounds = ErrorBounds(x=0.0, y=0.0, theta=1.0, distance_fraction=0.01, heading_rate=0.0)
    bounds.advance(1.0, 0.0, 1.0)
    assert bounds.x == pytest.approx(0.01 + 1.0 * 1.01)


def test_sensorless_recentering_preserves_previous_error_envelope() -> None:
    before, after = Pose(0.25, 1.0, 3.0), Pose(0.125, 1.0, math.pi)
    bounds = ErrorBounds(x=0.05, y=0.07, theta=0.02)
    bounds.recenter(before, after)
    assert after.x - bounds.x <= before.x - 0.05
    assert after.x + bounds.x >= before.x + 0.05
    assert bounds.y == 0.07
    assert bounds.theta >= abs(after.theta - before.theta) + 0.02
    bounds.advance(-1.0, 0.0, 2.0)
    covariance = bounds.covariance()
    assert covariance[0] > 0.0 and covariance[35] > 0.0
    assert covariance[14] == 1e6

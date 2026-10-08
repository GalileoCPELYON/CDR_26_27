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

"""The emulated board driving a kinematic plant: motions, docking and ingestion."""

import math
import time
from types import SimpleNamespace
from typing import Any, List, Optional, Tuple

from builtin_interfaces.msg import Time
from galileo_config.body import MotionLimits
from galileo_config.geometry import Pose
from galileo_config.walls import Wall, wall_contact
from galileo_hal_core.backend import (
    Outcome,
    RecalibrateMotion,
    RotateMotion,
    TranslateMotion,
)
from galileo_hal_sim.backend import SimBackend
from galileo_hal_sim.configuration import SimConfiguration
from galileo_hal_sim.controller import ControllerConfig
from galileo_hal_sim.estimator import SimEstimator
from galileo_hal_sim.odometry import OdometryErrorModel
from galileo_hal_sim.recalibration import RecalibrationConfig
from galileo_interfaces.msg import MotionOutcome
from nav_msgs.msg import Odometry
import pytest

PERIOD = 0.02
BUMPER = 0.125
CONTROLLER = ControllerConfig(
    v_max=0.4, w_max=2.0, v_min=0.03, w_min=0.06, k_lin=1.5, k_ang=3.0,
    linear_accel_max=0.8, angular_accel_max=4.0, translation_heading_w_max=0.5,
    dist_tolerance=0.015, angle_tolerance=0.02, stall_window=0.6,
    min_linear_progress=0.005, min_angular_progress=0.02,
)
PROFILE = RecalibrationConfig(
    approach_speed=0.12, contact_window=0.4, contact_progress=0.004,
    contact_margin=0.20, max_approach=0.50, max_contact_error=0.18,
    max_heading_error=0.15,
)
WEST = RecalibrateMotion(
    Wall.WEST, wall_contact(3.0, 2.0, Wall.WEST, BUMPER), span=(0.2, 1.8),
)


class Events:
    """Record what the backend reports to the HAL."""

    def __init__(self) -> None:
        self.faults: List[Tuple[str, bool]] = []
        self.health_changes = 0

    def backend_fault(self, detail: str, restart_required: bool = False) -> None:
        self.faults.append((detail, restart_required))

    def backend_health_changed(self) -> None:
        self.health_changes += 1


class Plant:
    """A robot that drives exactly as commanded, until something stops it."""

    def __init__(self, backend: SimBackend, pose: Pose, obstacle_x: float = -math.inf) -> None:
        self.backend = backend
        self.pose = pose
        self.seconds = 1.0
        # West of this, the robot centre cannot go: a wall or an obstacle.
        self.obstacle_x = obstacle_x
        self._measure()

    def advance(self) -> None:
        command = self.backend._command
        theta = self.pose.theta + command.angular * PERIOD
        x = self.pose.x + command.linear * math.cos(theta) * PERIOD
        y = self.pose.y + command.linear * math.sin(theta) * PERIOD
        self.pose = Pose(max(self.obstacle_x, x), y, theta)
        self.seconds += PERIOD
        self._measure()

    def _measure(self) -> None:
        stamp = Time(sec=int(self.seconds), nanosec=int(round(self.seconds % 1.0 * 1e9)) % 10**9)
        self.backend._estimator.ingest(self.pose, stamp, time.monotonic())


def _backend(scale: float = 1.0, start: Pose = Pose(0.4, 1.0, 0.0)) -> Any:
    """Return a board wired to fakes, believing it starts where it really does."""
    backend: Any = SimBackend()
    model = OdometryErrorModel(scale, 0.0)
    backend._config = SimConfiguration(model, CONTROLLER, PROFILE)
    backend._estimator = SimEstimator(model, start, (0.01, 0.01))
    backend._events = Events()
    backend._node = SimpleNamespace(get_logger=lambda: SimpleNamespace(
        info=lambda _: None, error=lambda _: None,
    ))
    backend._command_pub = SimpleNamespace(publish=lambda _: None)
    return backend


def _setup(start: Pose, obstacle_x: float = -math.inf, scale: float = 1.0) -> Tuple[Any, Plant]:
    backend = _backend(scale, start)
    return backend, Plant(backend, start, obstacle_x)


def _run(
    backend: SimBackend, plant: Plant, motion: Any, limit: float = 20.0,
    limits: Optional[MotionLimits] = None, commands: Optional[List[Any]] = None,
) -> Outcome:
    run = backend.begin(motion, limits or backend.nominal_limits)
    while plant.seconds < limit:
        result = run.step()
        if isinstance(result, Outcome):
            return result
        if commands is not None:
            commands.append(backend._command)
        plant.advance()
    raise AssertionError('the motion never ended')


def test_a_free_translation_completes_near_its_target() -> None:
    backend, plant = _setup(Pose(0.4, 1.0, 0.0))
    outcome = _run(backend, plant, TranslateMotion(0.3))
    assert outcome.code == MotionOutcome.SUCCEEDED and outcome.revision is None
    assert plant.pose.x == pytest.approx(0.7, abs=CONTROLLER.dist_tolerance)


def test_a_carrying_cap_slows_a_translation_and_its_ramps() -> None:
    caps = MotionLimits(0.2, 1.0, 0.4, 2.0)
    commands: List[Any] = []
    backend, plant = _setup(Pose(0.4, 1.0, 0.0))
    outcome = _run(backend, plant, TranslateMotion(0.6), limits=caps, commands=commands)
    assert outcome.code == MotionOutcome.SUCCEEDED, outcome.detail
    assert plant.pose.x == pytest.approx(1.0, abs=CONTROLLER.dist_tolerance)
    speeds = [command.linear for command in commands]
    assert max(speeds) == pytest.approx(caps.linear_speed)
    steps = [abs(b - a) / PERIOD for a, b in zip([0.0, *speeds], speeds)]
    assert max(steps) <= caps.linear_acceleration + 1e-9


def test_a_carrying_cap_slows_a_turn() -> None:
    caps = MotionLimits(0.2, 1.0, 0.4, 2.0)
    commands: List[Any] = []
    backend, plant = _setup(Pose(0.4, 1.0, 0.0))
    outcome = _run(backend, plant, RotateMotion(math.pi), limits=caps, commands=commands)
    assert outcome.code == MotionOutcome.SUCCEEDED, outcome.detail
    turns = [command.angular for command in commands]
    assert max(abs(turn) for turn in turns) == pytest.approx(caps.angular_speed)
    steps = [abs(b - a) / PERIOD for a, b in zip([0.0, *turns], turns)]
    assert max(steps) <= caps.angular_acceleration + 1e-9


def test_a_translation_against_an_obstacle_is_blocked() -> None:
    backend, plant = _setup(Pose(0.4, 1.0, math.pi), obstacle_x=0.35)
    outcome = _run(backend, plant, TranslateMotion(0.3))
    assert outcome.code == MotionOutcome.BLOCKED, outcome.detail
    assert 'translate' in outcome.detail


def test_docking_against_the_wall_infers_the_contact_and_corrects_the_pose() -> None:
    # Wheels over-reading by 2 %: the robot believes it is further west.
    backend, plant = _setup(Pose(0.4, 1.0, 0.0), obstacle_x=BUMPER, scale=1.02)
    before = backend.estimate()
    outcome = _run(backend, plant, WEST)
    assert outcome.code == MotionOutcome.CONTACT_INFERRED, outcome.detail
    estimate = backend.estimate()
    assert estimate is not None and before is not None
    assert outcome.revision == estimate.revision == before.revision + 1
    assert estimate.pose.x == pytest.approx(BUMPER, abs=0.005)
    assert estimate.last_contact_wall == int(Wall.WEST)


def test_an_early_stall_is_unconfirmed_and_leaves_the_pose() -> None:
    backend, plant = _setup(Pose(0.45, 1.0, 0.0), obstacle_x=0.35)
    outcome = _run(backend, plant, WEST)
    assert outcome.code == MotionOutcome.CONTACT_UNCONFIRMED, outcome.detail
    assert outcome.revision is None
    estimate = backend.estimate()
    assert estimate is not None and estimate.revision == 0


def test_an_approach_that_touches_nothing_reports_no_contact() -> None:
    backend, plant = _setup(Pose(0.45, 1.0, 0.0))
    outcome = _run(backend, plant, WEST)
    assert outcome.code == MotionOutcome.NO_CONTACT, outcome.detail
    estimate = backend.estimate()
    assert estimate is not None and estimate.revision == 0


def test_a_wall_beyond_the_approach_budget_is_refused_at_admission() -> None:
    backend, _ = _setup(Pose(1.2, 1.0, 0.0))
    estimate = backend.estimate()
    assert estimate is not None
    assert backend.admission_error(WEST, estimate)
    assert backend.admission_error(TranslateMotion(0.1), estimate) is None


def test_nothing_is_driven_before_the_first_measurement() -> None:
    with pytest.raises(RuntimeError):
        _backend().begin(TranslateMotion(0.1), MotionLimits(0.4, 2.0, 0.8, 4.0))


def test_a_withdrawn_grant_sends_zero_and_forgets_the_command() -> None:
    backend, plant = _setup(Pose(0.4, 1.0, 0.0))
    sent: List[Any] = []
    backend._command_pub = SimpleNamespace(publish=sent.append)
    run = backend.begin(TranslateMotion(0.3), backend.nominal_limits)
    for _ in range(10):
        run.step()
        backend.grant('session', 12.5, True)
        plant.advance()
    assert sent[-1].linear > 0.0 and sent[-1].valid_until == 12.5
    backend.grant('session', 12.6, False)
    backend.grant('session', 12.7, True)
    assert [message.linear for message in sent[-2:]] == [0.0, 0.0]
    assert [message.sequence for message in sent] == list(range(1, len(sent) + 1))
    assert {message.session_id for message in sent} == {'session'}


def _odometry(seconds: float, pose: Optional[Pose] = None, w: float = 1.0) -> Odometry:
    message = Odometry()
    message.header.stamp.sec = int(seconds)
    message.header.stamp.nanosec = int(round(seconds % 1.0 * 1e9)) % 10**9
    if pose is not None:
        message.pose.pose.position.x = pose.x
        message.pose.pose.position.y = pose.y
    message.pose.pose.orientation.w = w
    return message


def test_a_measurement_clock_going_back_requires_a_restart() -> None:
    backend = _backend()
    backend._on_raw_odom(_odometry(10.0))
    backend._on_raw_odom(_odometry(9.9))
    assert backend._events.faults == []
    backend._on_raw_odom(_odometry(9.0))
    assert backend._events.faults == [
        ('odometry clock reset: restart from a known pose', True),
    ]
    backend._on_raw_odom(_odometry(11.0))
    assert backend._estimator.last_seconds == 10.0, 'nothing is integrated after a reset'


def test_an_invalid_quaternion_is_a_fault_not_a_yaw() -> None:
    backend = _backend()
    backend._on_raw_odom(_odometry(1.0, w=0.0))
    assert backend._events.faults and 'quaternion' in backend._events.faults[-1][0]
    assert backend.estimate() is None


def test_a_non_finite_sample_is_rejected_until_a_valid_one_arrives() -> None:
    backend = _backend()
    backend._on_raw_odom(_odometry(1.0, Pose(math.nan, 0.0, 0.0)))
    assert backend.measurement_rejected and backend._events.health_changes == 1
    backend._on_raw_odom(_odometry(1.1, Pose(0.0, 0.0, 0.0)))
    assert not backend.measurement_rejected

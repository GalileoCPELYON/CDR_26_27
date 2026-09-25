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

"""Tests for the pure wall-recalibration logic of the simulation HAL."""

import asyncio
from dataclasses import replace
import math
from pathlib import Path
import threading
from typing import cast

from ament_index_python.packages import get_package_share_directory
from galileo_config.geometry import compose_pose, normalize_angle, Pose
from galileo_config.walls import Wall, wall_contact
from galileo_hal_sim.controller import ControllerConfig
from galileo_hal_sim.hal_sim_node import HalSim
from galileo_hal_sim.recalibration import (
    approach_controller_config,
    approach_distance,
    classify_approach,
    ContactVerdict,
    corrected_map_from_odom,
    is_within_reach,
    plausible_contact,
    RecalibrationConfig,
    validate_config,
)
import pytest
import yaml  # type: ignore[import-untyped]


BASE = ControllerConfig(
    v_max=0.4,
    w_max=2.0,
    v_min=0.03,
    w_min=0.06,
    k_lin=1.5,
    k_ang=3.0,
    linear_accel_max=0.8,
    angular_accel_max=4.0,
    translation_heading_w_max=0.5,
    dist_tolerance=0.015,
    angle_tolerance=0.02,
    stall_window=0.6,
    min_linear_progress=0.005,
    min_angular_progress=0.02,
)


def test_installed_profile_is_internally_consistent() -> None:
    path = Path(
        get_package_share_directory('galileo_hal_sim'), 'config', 'hal_sim.yaml',
    )
    with path.open(encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    common = document['/**']['ros__parameters']
    hal = document['/**/hal_sim']['ros__parameters']
    watchdog = document['/**/sim_command_watchdog']['ros__parameters']
    assert common['command_timeout'] > hal['control']['period']
    assert common['command_timeout'] > watchdog['check_period']
    validate_config(RecalibrationConfig(**hal['recalibrate']))


PROFILE = RecalibrationConfig(
    approach_speed=0.12,
    contact_window=0.4,
    contact_progress=0.004,
    contact_margin=0.20,
    max_approach=0.50,
    max_contact_error=0.12,
    max_heading_error=0.15,
)
WEST = wall_contact(3.0, 2.0, Wall.WEST, 0.125)
NORTH = wall_contact(3.0, 2.0, Wall.NORTH, 0.125)


class _Logger:

    def warning(self, _message: str) -> None:
        pass


class _PublicationState:

    def __init__(self, published_revision: int, timeout: float) -> None:
        self._pose_lock = threading.Lock()
        self._published_correction_revision = published_revision
        self._odom_stale_timeout = timeout
        self._control_period = 0.0001

    async def _sleep(self, duration: float) -> None:
        await asyncio.sleep(duration)

    def get_logger(self) -> _Logger:
        return _Logger()


def test_docking_slows_the_shared_controller_without_replacing_it() -> None:
    """Contact must be read from a short stall, not the mid-match window."""
    config = approach_controller_config(BASE, PROFILE)

    assert config.v_max == PROFILE.approach_speed
    assert config.v_min <= config.v_max
    assert config.stall_window == PROFILE.contact_window
    assert config.min_linear_progress == PROFILE.contact_progress
    # Everything that is not part of the docking profile stays shared.
    assert config.k_ang == BASE.k_ang
    assert config.angle_tolerance == BASE.angle_tolerance


def test_a_wall_beyond_the_budget_is_out_of_reach() -> None:
    """A long blind push at contact speed is refused, not attempted."""
    assert is_within_reach(Pose(0.5, 1.0, 0.0), WEST, PROFILE)
    assert not is_within_reach(Pose(1.2, 1.0, 0.0), WEST, PROFILE)


def test_the_commanded_budget_covers_the_believed_gap_plus_the_margin() -> None:
    """The margin absorbs exactly the error the recalibration exists to fix."""
    budget = approach_distance(Pose(0.4, 1.0, math.pi), WEST, PROFILE)

    assert math.isclose(budget, 0.275 + PROFILE.contact_margin)
    # A robot that believes it already touches still pushes by the margin.
    assert math.isclose(
        approach_distance(Pose(0.05, 1.0, math.pi), WEST, PROFILE),
        PROFILE.contact_margin,
    )


def test_loss_of_progress_is_contact_and_completion_is_its_absence() -> None:
    """The docking translation is read as a statement about the wall."""
    assert classify_approach(
        blocked=True, succeeded=False,
    ) is ContactVerdict.UNCONFIRMED
    assert classify_approach(
        blocked=True, succeeded=False, plausible=True,
    ) is ContactVerdict.INFERRED
    assert (
        classify_approach(blocked=False, succeeded=True)
        is ContactVerdict.NO_CONTACT
    )
    assert classify_approach(
        blocked=False, succeeded=False,
    ) is ContactVerdict.PROPAGATE


def test_the_correction_lands_entirely_in_the_table_transform() -> None:
    """Keep odom -> base_footprint continuous; only map -> odom jumps."""
    map_from_odom = Pose(0.25, 0.25, 0.0)
    odom_from_base = Pose(0.31, -0.04, 0.06)
    believed = compose_pose(map_from_odom, odom_from_base)

    correction = corrected_map_from_odom(map_from_odom, odom_from_base, WEST)
    corrected = compose_pose(correction, odom_from_base)

    assert math.isclose(corrected.x, WEST.coordinate, abs_tol=1e-12)
    assert math.isclose(
        normalize_angle(corrected.theta - WEST.heading),
        0.0,
        abs_tol=1e-12,
    )
    # The tangential coordinate is untouched: the wall says nothing about it.
    assert math.isclose(corrected.y, believed.y, abs_tol=1e-12)
    assert correction != map_from_odom


def test_a_second_contact_on_the_other_axis_bounds_the_remaining_error() -> None:
    """Two perpendicular walls are what pin a full planar pose."""
    map_from_odom = Pose(0.25, 0.25, 0.0)
    odom_from_base = Pose(1.4, 0.9, 1.2)

    west = corrected_map_from_odom(map_from_odom, odom_from_base, WEST)
    north = corrected_map_from_odom(west, odom_from_base, NORTH)
    corrected = compose_pose(north, odom_from_base)

    assert math.isclose(corrected.y, NORTH.coordinate, abs_tol=1e-12)
    assert math.isclose(
        normalize_angle(corrected.theta - NORTH.heading),
        0.0,
        abs_tol=1e-12,
    )
    # The first contact only survives on its own axis, which is why a routine
    # needs both walls rather than repeating one.
    assert math.isclose(
        compose_pose(west, odom_from_base).x,
        WEST.coordinate,
        abs_tol=1e-12,
    )


def test_an_undetectable_contact_profile_is_rejected() -> None:
    """A threshold a free approach cannot clear would fake contacts."""
    validate_config(PROFILE)

    with pytest.raises(ValueError, match='too large for the configured'):
        validate_config(
            replace(
                PROFILE,
                approach_speed=0.02,
                contact_window=0.1,
                contact_progress=0.05,
            )
        )
    with pytest.raises(ValueError, match='must be positive'):
        validate_config(
            replace(PROFILE, approach_speed=0.0)
        )


def test_recalibration_waits_for_its_exact_published_revision() -> None:
    """An older pose publication cannot acknowledge a newer correction."""
    current = cast(
        HalSim,
        _PublicationState(published_revision=4, timeout=0.001),
    )
    complete = cast(
        HalSim,
        _PublicationState(published_revision=5, timeout=0.001),
    )

    assert not asyncio.run(HalSim._await_published_correction(current, 5))
    assert asyncio.run(HalSim._await_published_correction(complete, 5))


def test_early_and_off_angle_stalls_do_not_establish_contact() -> None:
    """A blocked robot far from the intended face must not be relocated there."""
    assert not plausible_contact(Pose(0.5, 1.0, math.pi), WEST, PROFILE)
    assert not plausible_contact(Pose(0.13, 1.0, math.pi - 0.3), WEST, PROFILE)
    assert plausible_contact(Pose(0.13, 1.0, math.pi - 0.02), WEST, PROFILE)

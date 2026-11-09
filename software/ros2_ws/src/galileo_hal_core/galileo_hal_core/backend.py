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

"""
The one boundary below the HAL contract: what a drive backend must provide.

Everything the contract promises (ownership, permits, admission, emergency
stop, deadlines, public pose, status) is served once by ``HalNode``. A backend
only stands for the motor board: it estimates the pose, carries out one motion
at a time, and stops the moment it is no longer allowed to drive (ADR-015).
In simulation that board is emulated over Gazebo; on the robot it is the
STM32G473 behind SocketCAN. What crosses this boundary is therefore what the
CAN catalog will have to carry, and nothing more (ADR-034).
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Optional, Protocol, Tuple, TYPE_CHECKING, Union

from builtin_interfaces.msg import Time
from galileo_config.body import MotionLimits
from galileo_config.geometry import compose_pose, Pose
from galileo_config.landmarks import StackFace
from galileo_config.walls import ContactAxis, Wall, WallContact

if TYPE_CHECKING:
    from galileo_hal_core.configuration import HalConfiguration
    from rclpy.node import Node


@dataclass(frozen=True)
class Estimate:
    """
    One coherent state of the backend's pose estimator (ADR-012, ADR-022).

    Pose, correction, revision and envelope come from the same instant: the
    public ``localization/state`` is built from one snapshot and never pairs a
    new correction with an older measurement.
    """

    # Measurement time on the ROS clock; public stamps and source age use it.
    stamp: Time
    # Monotonic time the measurement reached the HAL; reception age uses it.
    received: float
    # Continuous local estimate, odom -> base_footprint.
    odom_pose: Pose
    linear: float
    angular: float
    # Whole table correction, map -> odom; it only moves on a declaration or
    # a wall contact, each of which increments ``revision``.
    map_from_odom: Pose
    revision: int
    # Table-frame error envelope (x, y, theta): bounds, not a covariance.
    bounds: Tuple[float, float, float]
    # Indicative 6x6 covariance of the local estimate, row-major.
    covariance: Tuple[float, ...]
    last_contact_wall: int = -1
    last_contact_stamp: Optional[Time] = None
    # The last contact was measured by the rear switches (ADR-065), not inferred.
    last_contact_confirmed: bool = False

    @property
    def pose(self) -> Pose:
        """Return the table pose, map -> base_footprint."""
        return compose_pose(self.map_from_odom, self.odom_pose)

    @property
    def seconds(self) -> float:
        """Return the measurement time in seconds of the ROS clock."""
        return float(self.stamp.sec) + float(self.stamp.nanosec) * 1e-9


@dataclass(frozen=True)
class GoToMotion:
    """Three-phase move to a table pose: turn, drive, turn."""

    target: Pose


@dataclass(frozen=True)
class RotateMotion:
    """Relative rotation along the shortest way."""

    angle: float


@dataclass(frozen=True)
class TranslateMotion:
    """Signed straight move holding the heading of its start."""

    distance: float
    # Forward approach the gripper's ToF sensors stop (ADR-066), with the
    # stack face ahead if it is a landmark, and the bound on its correction.
    sensed: bool = False
    face: Optional[StackFace] = None
    # From the reference point to the plate face, which meets the stack.
    reach: float = 0.0
    tolerance: float = 0.0


@dataclass(frozen=True)
class RecalibrateMotion:
    """Square up to one edge and dock against it (ADR-020)."""

    wall: Wall
    # What a flush contact against that edge pins down.
    contact: WallContact
    # Tangential span configured free for docking along that edge.
    span: Tuple[float, float]

    def along(self, pose: Pose) -> float:
        """Return where ``pose`` stands along the edge, which a contact leaves free."""
        return pose.y if self.contact.axis is ContactAxis.X else pose.x

    def within_span(self, pose: Pose) -> bool:
        """Return whether ``pose`` stands where docking is configured free."""
        return self.span[0] <= self.along(pose) <= self.span[1]


Motion = Union[GoToMotion, RotateMotion, TranslateMotion, RecalibrateMotion]


@dataclass(frozen=True)
class Progress:
    """A motion still running, with what action feedback reports."""

    # Feedback phase constant of the action being served, when it has one.
    phase: int = 0
    distance_remaining: float = 0.0
    angle_remaining: float = 0.0


@dataclass(frozen=True)
class Outcome:
    """How a motion ended, as a ``MotionOutcome`` code."""

    code: int
    detail: str
    # Set when the motion rewrote the table correction: the HAL answers only
    # once this revision has actually been published.
    revision: Optional[int] = None


class MotionRun(ABC):
    """One motion being carried out by the backend."""

    @abstractmethod
    def step(self) -> Union[Progress, Outcome]:
        """
        Advance the motion by one supervision period.

        Called only while the HAL still allows it: cancellation, emergency
        stop, lost permission, stale odometry and deadline end the motion
        before this is called again. Return ``Outcome`` once it is over.
        """


class BackendEvents(Protocol):
    """What a backend reports to the HAL on its own initiative."""

    def backend_fault(self, detail: str, restart_required: bool = False) -> None:
        """Latch a fault; ``restart_required`` when no acknowledgement may clear it."""

    def backend_health_changed(self) -> None:
        """Ask for the public status to be published now."""


class MotionBackend(ABC):
    """The motor board, emulated or real, below the one HAL contract."""

    # Published in HalStatus.backend, and as the diagnostics hardware id.
    name: str = ''
    hardware_id: str = ''

    @abstractmethod
    def attach(self, node: Node, config: HalConfiguration, events: BackendEvents) -> None:
        """
        Create the backend's private interfaces on the HAL node.

        The estimate boots at ``config.start_pose`` with the configured start
        envelope. Private topics stay below the HAL: nothing above may use
        them.
        """

    @property
    @abstractmethod
    def distance_tolerance(self) -> float:
        """Return the arrival tolerance on a distance, in metres."""

    @property
    @abstractmethod
    def angle_tolerance(self) -> float:
        """Return the arrival tolerance on a heading, in radians."""

    @property
    @abstractmethod
    def nominal_limits(self) -> MotionLimits:
        """Return the drive's own profile, which the HAL may only lower (ADR-047)."""

    @abstractmethod
    def estimate(self) -> Optional[Estimate]:
        """Return the latest coherent estimate, or None before the first one."""

    @property
    def measurement_rejected(self) -> bool:
        """Return whether the latest measurement was unusable."""
        return False

    def admission_error(self, motion: Motion, estimate: Estimate) -> Optional[str]:
        """
        Return why the backend itself cannot carry out ``motion``, or None.

        The HAL has already checked everything the contract states; this is
        for limits the backend owns, such as its docking reach (ADR-018).
        """
        return None

    @abstractmethod
    def begin(self, motion: Motion, limits: MotionLimits) -> MotionRun:
        """
        Start carrying out an admitted motion from the latest estimate.

        ``limits`` are at most ``nominal_limits``, cap by cap: the motion,
        its braking included, never goes above them (ADR-047).
        """

    @abstractmethod
    def grant(self, session: str, valid_until: float, allowed: bool) -> None:
        """
        Tell the drive whether it may carry out the current motion, and until when.

        Called every supervision period while a motion runs, and at every
        stop. ``valid_until`` is a monotonic deadline past which the drive
        must stop on its own, without waiting for the HAL; ``allowed`` false
        stops it now and forgets the motion's command. Called under the lock
        that serializes it with the emergency stop.
        """

    @abstractmethod
    def declare_pose(self, pose: Pose, bounds: Tuple[float, float, float]) -> Optional[int]:
        """
        Make the table pose ``pose`` with exactly the envelope ``bounds``.

        The whole change lands in map -> odom and forgets any wall contact.
        Return the correction revision whose publication proves it, or None
        when there is no estimate yet to anchor it to.
        """

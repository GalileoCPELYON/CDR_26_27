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

"""The motor board over SocketCAN, below the one HAL contract (ADR-034, ADR-048)."""

from __future__ import annotations

import math
import time
from typing import Callable, Optional, Tuple, Union

from galileo_can_catalog import Catalog, load_catalog
from galileo_config.body import MotionLimits
from galileo_config.geometry import Pose
from galileo_hal_can.board import LinkError, MotionStatus, MotorBoard, NODE
from galileo_hal_can.configuration import CanSettings, declare_parameters, load_settings
from galileo_hal_can.transport import SocketCanTransport, Transport
from galileo_hal_core.backend import (
    BackendEvents,
    Estimate,
    GoToMotion,
    Motion,
    MotionBackend,
    MotionRun,
    Outcome,
    Progress,
    RecalibrateMotion,
    RotateMotion,
    TranslateMotion,
)
from galileo_hal_core.configuration import HalConfiguration
from galileo_interfaces.action import GoToPose
from galileo_interfaces.msg import MotionOutcome
from rclpy.clock import Clock, ClockType
from rclpy.node import Node


# How often the board's liveness and queued faults are checked.
SUPERVISION_PERIOD = 0.05
PHASES = {
    'rotate_initial': GoToPose.Feedback.PHASE_ROTATE_INIT,
    'translate': GoToPose.Feedback.PHASE_TRANSLATE,
    'rotate_final': GoToPose.Feedback.PHASE_ROTATE_FINAL,
}

TransportFactory = Callable[[CanSettings, Catalog], Transport]


def socketcan(settings: CanSettings, catalog: Catalog) -> Transport:
    """Open the SocketCAN interface, receiving only what the motor board sends."""
    node = catalog.nodes[NODE]
    accepted = [
        (priority.code << 8 | node << 4, 0x7F0)
        for priority in catalog.classes.values() if priority.sender == 'board'
    ]
    return SocketCanTransport(settings.channel, accepted)


def outcome(status: MotionStatus) -> Outcome:
    """Return the HAL outcome of a terminal motion status of the board."""
    if status.state == 'succeeded':
        return Outcome(MotionOutcome.SUCCEEDED, 'motion completed')
    if status.state == 'blocked':
        return Outcome(
            MotionOutcome.BLOCKED,
            f'no progress, {status.distance_remaining:.3f} m and '
            f'{status.angle_remaining:.3f} rad left',
        )
    if status.state == 'stopped' and status.cause == 'expired':
        # The board stopped on its own: the renewals did not reach it in time.
        return Outcome(
            MotionOutcome.TRANSPORT_LOST, 'the right to drive expired on the motor board',
        )
    verb = {'rejected': 'refused', 'stopped': 'stopped'}.get(status.state, 'failed')
    return Outcome(MotionOutcome.INTERNAL_ERROR, f'the motor board {verb} the motion: '
                   f'{status.cause}')


class CanRun(MotionRun):
    """One motion carried out by the board, followed through its transaction."""

    def __init__(
        self, board: MotorBoard, txn: int, settings: CanSettings, start: Progress, goto: bool,
    ) -> None:
        self._board = board
        self._txn = txn
        self._settings = settings
        self._progress = start
        self._goto = goto
        self._sent = time.monotonic()
        self._attempts = 1

    def step(self) -> Union[Progress, Outcome]:
        """Report the board's progress, sending the motion again until it is answered."""
        status = self._board.status(self._txn)
        if status is None:
            if time.monotonic() - self._sent < self._settings.reply_timeout:
                return self._progress
            if self._attempts >= self._settings.attempts:
                return Outcome(
                    MotionOutcome.TRANSPORT_LOST, 'the motor board never answered the motion',
                )
            self._board.resend(self._txn)
            self._sent = time.monotonic()
            self._attempts += 1
            return self._progress
        if status.state != 'running':
            return outcome(status)
        self._progress = Progress(
            PHASES.get(status.phase, 0) if self._goto else 0,
            status.distance_remaining, status.angle_remaining,
        )
        return self._progress


class CanBackend(MotionBackend):
    """
    Stand for the G473 motor board through the CAN catalogue.

    The link opens when the HAL starts: a board that does not answer, or runs
    another catalogue, stops the HAL there instead of letting it drive. The
    starting pose is then declared to the board, so its estimate boots where
    the operator put the robot, as the simulated one does.
    """

    name = 'can'
    hardware_id = 'motors_g473'

    _node: Node
    _events: BackendEvents
    _settings: CanSettings
    _board: MotorBoard
    _transport: Transport

    def __init__(
        self, transport: TransportFactory = socketcan, catalog: Optional[Catalog] = None,
    ) -> None:
        self._make_transport = transport
        self._catalog = catalog
        self._health: Tuple[object, object] = (None, None)

    def attach(self, node: Node, config: HalConfiguration, events: BackendEvents) -> None:
        """Open the link, declare the starting pose and supervise the board's liveness."""
        declare_parameters(node)
        settings = load_settings(lambda name: node.get_parameter(name).value)
        if settings.grant_margin >= config.command_timeout:
            raise ValueError('can.grant_margin must be shorter than command_timeout')
        catalog = self._catalog if self._catalog is not None else load_catalog()
        heartbeat = catalog.message('motors_heartbeat').period
        if heartbeat is None or settings.heartbeat_timeout <= heartbeat:
            raise ValueError('can.heartbeat_timeout must exceed the heartbeat period')
        self._node, self._events, self._settings = node, events, settings
        self._transport = self._make_transport(settings, catalog)
        self._board = MotorBoard(
            catalog, self._transport, lambda: node.get_clock().now().nanoseconds * 1e-9,
        )
        self._transport.start(self._board.on_frame)
        try:
            identity = self._board.open_link(settings.link_timeout, settings.reply_timeout)
            position, heading = config.start_position_bound, config.start_heading_bound
            revision, reason = self._board.declare(
                config.start_pose, (position, position, heading),
                settings.reply_timeout, settings.attempts,
            )
            if revision is None:
                raise LinkError(f'the starting pose could not be declared: {reason}')
        except LinkError:
            self._transport.close()
            raise
        node.get_logger().info(
            f'motor board linked on {settings.channel}: boot 0x{identity.boot_id:04X}, '
            f'firmware build 0x{identity.firmware_build:08X}, '
            f'catalogue 0x{identity.fingerprint:08X}'
        )
        node.create_timer(
            SUPERVISION_PERIOD, self._supervise, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    @property
    def distance_tolerance(self) -> float:
        """Return the board's arrival tolerance on a distance."""
        return self._board.profile.distance_tolerance

    @property
    def angle_tolerance(self) -> float:
        """Return the board's arrival tolerance on a heading."""
        return self._board.profile.angle_tolerance

    @property
    def nominal_limits(self) -> MotionLimits:
        """Return the pace profile the board announced."""
        return self._board.profile.limits

    def estimate(self) -> Optional[Estimate]:
        """Return the latest estimate whose four frames and correction all arrived."""
        return self._board.estimate()

    @property
    def measurement_rejected(self) -> bool:
        """Return whether the latest estimate frame was malformed."""
        return self._board.measurement_rejected

    def admission_error(self, motion: Motion, estimate: Estimate) -> Optional[str]:
        """Refuse what the board cannot carry out."""
        if isinstance(motion, RecalibrateMotion):
            return 'Recalibrate is not in the CAN catalogue yet: the motor board cannot dock'
        if not self._board.motors_online:
            return 'the motor board reports a drive motor offline'
        return None

    def begin(self, motion: Motion, limits: MotionLimits) -> MotionRun:
        """Send the motion and its caps; the board starts it once granted."""
        txn = self._board.begin(motion, limits)
        return CanRun(self._board, txn, self._settings, self._initial(motion),
                      isinstance(motion, GoToMotion))

    def grant(self, session: str, valid_until: float, allowed: bool) -> None:
        """Renew the board's right to drive, as a duration counted from reception."""
        duration = valid_until - time.monotonic() - self._settings.grant_margin
        self._board.grant(allowed, duration)

    def declare_pose(self, pose: Pose, bounds: Tuple[float, float, float]) -> Optional[int]:
        """Declare the table pose to the board; return the revision it answered."""
        # Bounded by reply_timeout x attempts: the robot stands still meanwhile.
        revision, reason = self._board.declare(
            pose, bounds, self._settings.reply_timeout, self._settings.attempts,
        )
        if revision is None:
            self._node.get_logger().warning(reason)
        return revision

    def _initial(self, motion: Motion) -> Progress:
        if isinstance(motion, RotateMotion):
            return Progress(angle_remaining=motion.angle)
        if isinstance(motion, GoToMotion):
            estimate = self._board.estimate()
            distance = 0.0 if estimate is None else math.hypot(
                motion.target.x - estimate.pose.x, motion.target.y - estimate.pose.y)
            return Progress(GoToPose.Feedback.PHASE_ROTATE_INIT, distance)
        if isinstance(motion, TranslateMotion):
            return Progress(distance_remaining=motion.distance)
        return Progress()

    def _supervise(self) -> None:
        for fault in self._board.check(time.monotonic(), self._settings.heartbeat_timeout):
            self._node.get_logger().error(fault.detail)
            self._events.backend_fault(fault.detail, fault.restart_required)
        health = self._board.health
        reported = (health.get('failures'), health.get('warnings'))
        if health and reported != self._health:
            self._health = reported
            failures, warnings = (', '.join(sorted(item)) if isinstance(item, frozenset)
                                  else '' for item in reported)
            if failures or warnings:
                self._node.get_logger().warning(
                    f'motor board self-test: failed [{failures}], warned [{warnings}]')

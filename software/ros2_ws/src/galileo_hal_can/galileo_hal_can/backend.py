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
from typing import Callable, Dict, Optional, Tuple, Union

from galileo_can_catalog import Catalog, load_catalog
from galileo_config.body import MotionLimits
from galileo_config.geometry import Pose
from galileo_hal_can.board import (
    ApproachResult, DockResult, LinkError, MotionStatus, MotorBoard, NODE,
)
from galileo_hal_can.configuration import CanSettings, declare_parameters, load_settings
from galileo_hal_can.transport import (
    DATAGRAM_PREFIX, DatagramTransport, SocketCanTransport, Transport,
)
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
from galileo_interfaces.action import GoToPose, Recalibrate
from galileo_interfaces.msg import MotionOutcome
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node


# How often the board's liveness and queued faults are checked.
SUPERVISION_PERIOD = 0.05
# The board's phases, as the feedback of the action being served reads them.
GOTO_PHASES = {
    'rotate_initial': GoToPose.Feedback.PHASE_ROTATE_INIT,
    'translate': GoToPose.Feedback.PHASE_TRANSLATE,
    'rotate_final': GoToPose.Feedback.PHASE_ROTATE_FINAL,
}
DOCK_PHASES = {
    'face_wall': Recalibrate.Feedback.PHASE_FACE_WALL,
    'approach': Recalibrate.Feedback.PHASE_APPROACH,
}

TransportFactory = Callable[[CanSettings, Catalog], Transport]


def board_frames(catalog: Catalog, node: str = NODE) -> list[Tuple[int, int]]:
    """Return the (identifier, mask) pairs of every frame one board sends, the motor board's."""
    code = catalog.nodes[node]
    return [
        (priority.code << 8 | code << 4, 0x7F0)
        for priority in catalog.classes.values() if priority.sender == 'board'
    ]


def socketcan(settings: CanSettings, catalog: Catalog) -> Transport:
    """Open the SocketCAN interface, receiving only what the motor board sends."""
    return SocketCanTransport(settings.channel, board_frames(catalog))


def bus(settings: CanSettings, catalog: Catalog) -> Transport:
    """Open the bus ``can.channel`` names: ``sim:<bus>`` in simulation, else SocketCAN."""
    if settings.channel.startswith(DATAGRAM_PREFIX):
        return DatagramTransport(settings.channel[len(DATAGRAM_PREFIX):], board_frames(catalog))
    return socketcan(settings, catalog)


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


def dock_outcome(result: DockResult) -> Outcome:
    """Return the HAL outcome of a docking's verdict (ADR-020, ADR-022, ADR-065)."""
    if result.verdict == 'confirmed':
        return Outcome(
            MotionOutcome.CONTACT_CONFIRMED,
            'wall contact measured by both rear switches; envelope tightened',
            revision=result.revision,
        )
    if result.verdict == 'inferred':
        return Outcome(
            MotionOutcome.CONTACT_INFERRED,
            'rear switches silent: sensorless wall contact inferred; uncertainty retained',
            revision=result.revision,
        )
    if result.verdict == 'unconfirmed':
        return Outcome(
            MotionOutcome.CONTACT_UNCONFIRMED,
            f'unconfirmed contact: normal residual {result.normal_residual:.3f} m, '
            f'heading residual {result.heading_residual:.3f} rad; pose not corrected',
        )
    return Outcome(
        MotionOutcome.NO_CONTACT,
        'travelled the whole approach budget without touching the wall; '
        'the table pose was left uncorrected',
    )


def approach_outcome(result: ApproachResult) -> Outcome:
    """Return the HAL outcome of an approach's verdict (ADR-066)."""
    rows = ', '.join(sorted(result.rows)) or 'none'
    if result.verdict == 'measured':
        return Outcome(
            MotionOutcome.SUCCEEDED,
            f'stopped at the stack, its face measured one axis ({result.residual:+.4f} m)',
            revision=result.revision,
        )
    if result.verdict == 'stopped':
        return Outcome(MotionOutcome.SUCCEEDED, f'stopped at what the sensors saw (rows: {rows})')
    if result.verdict == 'stalled':
        return Outcome(MotionOutcome.BLOCKED, 'no sensor saw anything: stopped by a stall')
    return Outcome(MotionOutcome.SUCCEEDED, 'travelled the whole distance, nothing seen')


class CanRun(MotionRun):
    """One motion carried out by the board, followed through its transaction."""

    def __init__(
        self, board: MotorBoard, txn: int, settings: CanSettings, start: Progress,
        phases: Dict[str, int], docking: bool = False, approaching: bool = False,
    ) -> None:
        self._board = board
        self._txn = txn
        self._settings = settings
        self._progress = start
        self._phases = phases
        self._docking = docking
        self._approaching = approaching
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
        if status.state == 'concluded':
            # The verdict leaves before the status: until it is read again,
            # the docking or the approach is still being concluded.
            if self._approaching:
                approach = self._board.approach_result(self._txn)
                return self._progress if approach is None else approach_outcome(approach)
            result = self._board.dock_result(self._txn)
            if result is None:
                return self._progress
            return dock_outcome(result)
        if status.state != 'running':
            ended = outcome(status)
            if self._docking and ended.code == MotionOutcome.BLOCKED:
                return Outcome(ended.code, f'could not square up to the wall: {ended.detail}')
            return ended
        self._progress = Progress(
            self._phases.get(status.phase, 0), status.distance_remaining, status.angle_remaining,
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
        self, transport: TransportFactory = bus, catalog: Optional[Catalog] = None,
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
        # What the board itself applies, for whoever needs to know when a
        # blocked result is due; set by the board, never by a parameter file.
        node.declare_parameter(
            'board.stall_window', self._board.stall_window,
            ParameterDescriptor(
                read_only=True,
                description='Read from the motor board (motors_stall) when the link opened.',
            ),
            ignore_override=True,
        )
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
        if isinstance(motion, RecalibrateMotion) and (
            motion.contact.remaining_approach(estimate.pose) > self._board.max_approach
        ):
            # The board's own budget (ADR-018): a long blind push crosses
            # ground the robot cannot see. It would refuse it too.
            return (
                'Recalibrate pose is beyond the docking approach budget; '
                'navigate closer to the edge first'
            )
        if not self._board.motors_online:
            return 'the motor board reports a drive motor offline'
        return None

    def begin(self, motion: Motion, limits: MotionLimits) -> MotionRun:
        """Send the motion and its caps; the board starts it once granted."""
        txn = self._board.begin(motion, limits)
        if isinstance(motion, RecalibrateMotion):
            return CanRun(self._board, txn, self._settings, self._initial(motion),
                          DOCK_PHASES, docking=True)
        phases = GOTO_PHASES if isinstance(motion, GoToMotion) else {}
        approaching = isinstance(motion, TranslateMotion) and motion.sensed
        return CanRun(self._board, txn, self._settings, self._initial(motion), phases,
                      approaching=approaching)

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
        if isinstance(motion, RecalibrateMotion):
            estimate = self._board.estimate()
            return Progress(
                Recalibrate.Feedback.PHASE_FACE_WALL,
                0.0 if estimate is None else motion.contact.remaining_approach(estimate.pose),
            )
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

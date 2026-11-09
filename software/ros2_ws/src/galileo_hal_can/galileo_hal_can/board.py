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
The motor board seen through the CAN catalogue: link, estimate, motions, declarations.

Protocol state only, without ROS. Frames arrive on the transport's thread,
calls come from the HAL's executor, one lock between them. Nothing here calls
back into the HAL: faults wait in a queue that the backend drains on its own
thread, so reception never waits on the HAL's locks (ADR-048).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import secrets
import threading
import time
from typing import Callable, Dict, List, Mapping, Optional, Tuple

from builtin_interfaces.msg import Time
from galileo_can_catalog import Catalog, CodecError, Value
from galileo_config.body import MotionLimits
from galileo_config.geometry import normalize_angle, Pose
from galileo_config.walls import ContactAxis
from galileo_hal_can.board_clock import BoardClock
from galileo_hal_can.transport import Frame, Transport
from galileo_hal_core.backend import (
    Estimate,
    GoToMotion,
    Motion,
    RecalibrateMotion,
    RotateMotion,
    TranslateMotion,
)


NODE = 'motors'
ESTIMATE_PARTS = ('estimate_pose', 'estimate_twist', 'estimate_bounds', 'estimate_sigma')
# Unobserved out-of-plane states must not advertise perfect certainty.
UNOBSERVED_VARIANCE = 1e6
# A board clock that goes back by more than this did not just reorder frames.
CLOCK_RESET_MS = 500
PENDING_SAMPLES = 8
KEPT_REVISIONS = 8
KEPT_MOTIONS = 4

Values = Mapping[str, Value]


class LinkError(RuntimeError):
    """The motor board did not open the link."""


@dataclass(frozen=True)
class Profile:
    """The board's own pace profile, which the HAL may only lower, and its tolerances."""

    limits: MotionLimits
    distance_tolerance: float
    angle_tolerance: float


@dataclass(frozen=True)
class Identity:
    """Who answered the link: boot, catalogue and firmware build."""

    boot_id: int
    fingerprint: int
    firmware_build: int


@dataclass(frozen=True)
class MotionStatus:
    """The latest motion_status of one transaction."""

    state: str
    phase: str
    distance_remaining: float
    angle_remaining: float
    cause: str


@dataclass(frozen=True)
class DockResult:
    """The verdict of one docking: the contact is in the correction of revision if believed."""

    verdict: str
    revision: int
    normal_residual: float
    heading_residual: float


@dataclass(frozen=True)
class ApproachResult:
    """The verdict of one approach on the ToF sensors (ADR-066)."""

    verdict: str
    revision: int
    residual: float
    rows: frozenset[str]


def approach_command(motion: TranslateMotion, heading: Optional[float]) -> Dict[str, object]:
    """
    Return the motion_approach fields of a sensed translation (ADR-066).

    Its stack face, when it has one, is the landmark: where the reference
    point stands with the plate face on it. Without one, the direction is
    the table axis the heading is nearest, which only a landmark reads.
    """
    face = motion.face
    if face is not None:
        axis, sign = face.axis, face.direction
    else:
        quarter = round((heading or 0.0) / (math.pi / 2.0)) % 4
        axis = ContactAxis.X if quarter % 2 == 0 else ContactAxis.Y
        sign = 1.0 if quarter in (0, 1) else -1.0
    names = {(ContactAxis.X, 1.0): 'x_positive', (ContactAxis.X, -1.0): 'x_negative',
             (ContactAxis.Y, 1.0): 'y_positive', (ContactAxis.Y, -1.0): 'y_negative'}
    return {
        'distance': motion.distance,
        'direction': names[(axis, sign)],
        'landmark': face is not None,
        'coordinate': 0.0 if face is None else face.coordinate - face.direction * motion.reach,
        'tolerance': motion.tolerance,
    }


@dataclass(frozen=True)
class Fault:
    """A board failure the HAL must latch."""

    detail: str
    restart_required: bool = False


def _number(values: Values, name: str) -> float:
    value = values[name]
    assert isinstance(value, (int, float)) and not isinstance(value, bool)
    return float(value)


def _integer(values: Values, name: str) -> int:
    value = values[name]
    assert isinstance(value, int) and not isinstance(value, bool)
    return value


def _label(values: Values, name: str) -> str:
    value = values[name]
    assert isinstance(value, str)
    return value


def _pose(values: Values) -> Pose:
    return Pose(_number(values, 'x'), _number(values, 'y'), _number(values, 'theta'))


def _ros_time(seconds: float) -> Time:
    whole = math.floor(seconds)
    return Time(sec=int(whole), nanosec=min(int(round((seconds - whole) * 1e9)), 999_999_999))


class MotorBoard:
    """Everything the Pi knows of the motor board, and every frame it sends it."""

    def __init__(
        self, catalog: Catalog, transport: Transport, ros_now: Callable[[], float],
    ) -> None:
        self._catalog = catalog
        self._transport = transport
        self._ros_now = ros_now
        self._lock = threading.Lock()
        self._changed = threading.Condition(self._lock)
        self._nonce = secrets.randbelow(0xFFFF) + 1
        self._clock = BoardClock()
        self._faults: List[Fault] = []
        # Link
        self._verdict: Optional[str] = None
        self._acknowledged_boot: Optional[int] = None
        self._identity: Optional[Identity] = None
        self._boot_id: Optional[int] = None
        self._profile: Optional[Profile] = None
        self._max_approach: Optional[float] = None
        self._stall_window: Optional[float] = None
        self._restarted = False
        # Liveness
        self._heartbeat_at: Optional[float] = None
        self._status: frozenset[str] = frozenset()
        self._silent = False
        self._send_failed = False
        self._health: Dict[str, Value] = {}
        # Estimate
        self._pending: Dict[int, Dict[str, Values]] = {}
        self._corrections: Dict[int, Pose] = {}
        self._estimate: Optional[Estimate] = None
        self._last_stamp: Optional[int] = None
        self._rejected = False
        # Motions and declarations
        self._txn = 0
        self._req = 0
        self._outbox: Dict[int, List[Tuple[str, Dict[str, object]]]] = {}
        self._statuses: Dict[int, MotionStatus] = {}
        self._results: Dict[int, DockResult] = {}
        self._approaches: Dict[int, ApproachResult] = {}
        # The edge each docking pushes, and the last contact the board
        # believed: its correction revision, edge, whether the rear switches
        # measured it (ADR-065), and the time of the first estimate that
        # carried it. A later revision forgets it (ADR-020).
        self._walls: Dict[int, int] = {}
        self._contact: Optional[Tuple[int, int, bool, Optional[Time]]] = None
        self._declared: Dict[int, Tuple[str, int]] = {}
        self._ranges: Dict[str, Value] = {}
        self._handlers: Dict[str, Callable[[Values, float], None]] = {
            'link_ack': self._on_link_ack,
            'motors_identity': self._on_identity,
            'motors_profile': self._on_profile,
            'motors_docking': self._on_docking,
            'motors_stall': self._on_stall,
            'motors_heartbeat': self._on_heartbeat,
            'motors_health': self._on_health,
            'motion_status': self._on_motion_status,
            'dock_result': self._on_dock_result,
            'approach_result': self._on_approach_result,
            'gripper_ranges': self._on_gripper_ranges,
            'pose_declared': self._on_declared,
            'correction': self._on_correction,
            **{part: self._on_estimate_part(part) for part in ESTIMATE_PARTS},
        }

    # Reception (transport thread) --------------------------------------------

    def on_frame(self, frame: Frame) -> None:
        """Take one received frame into the board state."""
        now = time.monotonic()
        message = self._catalog.by_identifier.get(frame.identifier)
        if message is None or message.node != NODE or message.sender != 'board':
            return
        try:
            values = message.decode(frame.data)
        except CodecError:
            with self._lock:
                # A refused measurement must not pass for a missing one.
                if message.name in ESTIMATE_PARTS or message.name == 'correction':
                    self._rejected = True
            return
        handler = self._handlers.get(message.name)
        if handler is None:
            return
        with self._changed:
            handler(values, now)
            self._changed.notify_all()

    def _on_link_ack(self, values: Values, now: float) -> None:
        if _integer(values, 'nonce') == self._nonce:
            self._verdict = _label(values, 'verdict')
            self._acknowledged_boot = _integer(values, 'boot_id')

    def _on_identity(self, values: Values, now: float) -> None:
        if self._acknowledged_boot is not None:
            self._identity = Identity(
                self._acknowledged_boot,
                _integer(values, 'fingerprint'),
                _integer(values, 'firmware_build'),
            )

    def _on_profile(self, values: Values, now: float) -> None:
        try:
            profile = Profile(
                MotionLimits(*(_number(values, name) for name in (
                    'linear_speed', 'angular_speed',
                    'linear_acceleration', 'angular_acceleration'))),
                _number(values, 'distance_tolerance'),
                _number(values, 'angle_tolerance'),
            )
        except ValueError:
            self._fault('the motor board sent a profile without a positive limit', True)
            return
        if self._profile is None:
            self._profile = profile
        elif profile != self._profile:
            # Every admitted motion was judged against the first one.
            self._fault('the motor board changed its profile while linked', True)

    def _on_docking(self, values: Values, now: float) -> None:
        max_approach = _number(values, 'max_approach')
        if self._max_approach is None:
            self._max_approach = max_approach
        elif max_approach != self._max_approach:
            # Every admitted docking was judged against the first one.
            self._fault('the motor board changed its docking profile while linked', True)

    def _on_stall(self, values: Values, now: float) -> None:
        window = _number(values, 'window')
        if self._stall_window is None:
            self._stall_window = window
        elif window != self._stall_window:
            self._fault('the motor board changed its stall window while linked', True)

    def _on_heartbeat(self, values: Values, now: float) -> None:
        boot_id = _integer(values, 'boot_id')
        uptime = _integer(values, 'uptime_ms')
        if self._boot_id is not None and boot_id != self._boot_id and not self._restarted:
            self._restarted = True
            self._fault(
                'the motor board restarted: its motions, declared pose and correction are '
                'gone; restart the HAL and declare the pose again', True,
            )
        self._clock.heartbeat(uptime, now)
        self._clock.observe(uptime, self._ros_now(), now)
        self._heartbeat_at = now
        self._silent = False
        status = values['status']
        assert isinstance(status, frozenset)
        self._status = status

    def _on_health(self, values: Values, now: float) -> None:
        self._health = dict(values)

    def _on_motion_status(self, values: Values, now: float) -> None:
        txn = _integer(values, 'txn')
        if txn == 0:
            return
        self._statuses[txn] = MotionStatus(
            _label(values, 'state'), _label(values, 'phase'),
            _number(values, 'distance_remaining'), _number(values, 'angle_remaining'),
            _label(values, 'cause'),
        )
        while len(self._statuses) > KEPT_MOTIONS:
            del self._statuses[next(iter(self._statuses))]

    def _on_dock_result(self, values: Values, now: float) -> None:
        txn = _integer(values, 'txn')
        result = DockResult(
            _label(values, 'verdict'), _integer(values, 'revision'),
            _number(values, 'normal_residual'), _number(values, 'heading_residual'),
        )
        # Read before the first estimate of the contact's revision, which the
        # board sends after it: that estimate already carries the contact.
        if (result.verdict in ('inferred', 'confirmed') and txn in self._walls
                and txn not in self._results):
            self._contact = (
                result.revision, self._walls[txn], result.verdict == 'confirmed', None)
        self._results[txn] = result
        while len(self._results) > KEPT_MOTIONS:
            del self._results[next(iter(self._results))]

    def _on_approach_result(self, values: Values, now: float) -> None:
        rows = values['rows']
        assert isinstance(rows, frozenset)
        self._approaches[_integer(values, 'txn')] = ApproachResult(
            _label(values, 'verdict'), _integer(values, 'revision'),
            _number(values, 'residual'), rows,
        )
        while len(self._approaches) > KEPT_MOTIONS:
            del self._approaches[next(iter(self._approaches))]

    def _on_gripper_ranges(self, values: Values, now: float) -> None:
        # Diagnostics only: what the gripper sees ahead.
        self._ranges = dict(values)

    def _on_declared(self, values: Values, now: float) -> None:
        self._declared[_integer(values, 'req')] = (
            _label(values, 'verdict'), _integer(values, 'revision'))

    def _on_correction(self, values: Values, now: float) -> None:
        self._corrections[_integer(values, 'revision')] = _pose(values)
        while len(self._corrections) > KEPT_REVISIONS:
            del self._corrections[min(self._corrections)]
        self._complete(now)

    def _on_estimate_part(self, part: str) -> Callable[[Values, float], None]:
        def take(values: Values, now: float) -> None:
            stamp = self._clock.unwrap(_integer(values, 'stamp_ms'), now)
            if stamp is None:
                return
            self._clock.observe(stamp, self._ros_now(), now)
            if self._last_stamp is not None and stamp <= self._last_stamp:
                # Duplicates and reordered frames never refresh the estimate.
                if stamp < self._last_stamp - CLOCK_RESET_MS and not self._restarted:
                    self._fault('the motor board clock went backwards', True)
                return
            self._pending.setdefault(stamp, {})[part] = values
            while len(self._pending) > PENDING_SAMPLES:
                del self._pending[min(self._pending)]
            self._complete(now)
        return take

    def _complete(self, now: float) -> None:
        """Publish the newest sample whose four frames and correction have all arrived."""
        for stamp in sorted(self._pending, reverse=True):
            parts = self._pending[stamp]
            if len(parts) < len(ESTIMATE_PARTS):
                continue
            twist = parts['estimate_twist']
            revision = _integer(twist, 'revision')
            correction = self._corrections.get(revision)
            seconds = self._clock.to_ros(stamp)
            if correction is None or seconds is None:
                continue
            bounds, sigma = parts['estimate_bounds'], parts['estimate_sigma']
            covariance = [0.0] * 36
            for index, axis in ((0, 'x'), (7, 'y'), (35, 'theta')):
                covariance[index] = _number(sigma, axis) ** 2
            for index in (14, 21, 28):
                covariance[index] = UNOBSERVED_VARIANCE
            stamp_time = _ros_time(seconds)
            wall, confirmed, contact_stamp = -1, False, None
            if self._contact is not None and self._contact[0] == revision:
                _, wall, confirmed, contact_stamp = self._contact
                contact_stamp = contact_stamp or stamp_time
                self._contact = (revision, wall, confirmed, contact_stamp)
            self._estimate = Estimate(
                stamp=stamp_time,
                received=now,
                odom_pose=_pose(parts['estimate_pose']),
                linear=_number(twist, 'linear'),
                angular=_number(twist, 'angular'),
                map_from_odom=correction,
                revision=revision,
                bounds=(_number(bounds, 'x'), _number(bounds, 'y'), _number(bounds, 'theta')),
                covariance=tuple(covariance),
                last_contact_wall=wall,
                last_contact_stamp=contact_stamp,
                last_contact_confirmed=confirmed,
            )
            self._last_stamp = stamp
            self._rejected = False
            for older in [key for key in self._pending if key <= stamp]:
                del self._pending[older]
            return

    def _fault(self, detail: str, restart_required: bool = False) -> None:
        self._faults.append(Fault(detail, restart_required))

    # Link (HAL thread) -------------------------------------------------------

    def open_link(self, timeout: float, retry: float) -> Identity:
        """Open the link, and wait for the board's identity and profiles; LinkError if not."""
        deadline = time.monotonic() + timeout
        request = {'nonce': self._nonce, 'fingerprint': self._catalog.fingerprint}
        while True:
            self._send('link_open', request)
            with self._changed:
                self._changed.wait_for(lambda: self._verdict is not None, retry)
                verdict = self._verdict
            if verdict is not None:
                break
            if time.monotonic() >= deadline:
                raise LinkError('the motor board did not answer link_open')
        if verdict != 'open':
            raise LinkError(f'the motor board refused the link: {verdict}')
        with self._changed:
            ready = self._changed.wait_for(
                lambda: (self._identity is not None and self._profile is not None
                         and self._max_approach is not None and self._stall_window is not None),
                max(0.0, deadline - time.monotonic()),
            )
            identity = self._identity
            if not ready or identity is None:
                raise LinkError('the motor board opened the link without its identity or profiles')
            if identity.fingerprint != self._catalog.fingerprint:
                raise LinkError(
                    f'the motor board runs catalogue 0x{identity.fingerprint:08X}, '
                    f'the Pi 0x{self._catalog.fingerprint:08X}')
            self._boot_id = identity.boot_id
            self._heartbeat_at = time.monotonic()
        return identity

    @property
    def profile(self) -> Profile:
        """Return the profile the board sent when the link opened."""
        with self._lock:
            assert self._profile is not None, 'the link is not open'
            return self._profile

    @property
    def max_approach(self) -> float:
        """Return the longest believed distance to an edge the board docks from."""
        with self._lock:
            assert self._max_approach is not None, 'the link is not open'
            return self._max_approach

    @property
    def stall_window(self) -> float:
        """Return how long a motion of the board may make no progress before it ends blocked."""
        with self._lock:
            assert self._stall_window is not None, 'the link is not open'
            return self._stall_window

    @property
    def motors_online(self) -> bool:
        """Return whether the board's last heartbeat reports both drive motors online."""
        with self._lock:
            return {'left_motor_online', 'right_motor_online'} <= self._status

    @property
    def health(self) -> Dict[str, Value]:
        """Return the board's latest self-test verdicts and supply."""
        with self._lock:
            return dict(self._health)

    def check(self, now: float, heartbeat_timeout: float) -> List[Fault]:
        """Return the faults found since the last check, a silent board included."""
        with self._lock:
            if (self._boot_id is not None and self._heartbeat_at is not None
                    and not self._silent and now - self._heartbeat_at > heartbeat_timeout):
                self._silent = True
                self._fault(f'the motor board has been silent for {heartbeat_timeout:g} s')
            faults, self._faults = self._faults, []
            return faults

    # Estimate ----------------------------------------------------------------

    def estimate(self) -> Optional[Estimate]:
        """Return the latest coherent estimate, or None before the first one."""
        with self._lock:
            return self._estimate

    @property
    def measurement_rejected(self) -> bool:
        """Return whether the latest estimate frame was refused by the codec."""
        with self._lock:
            return self._rejected

    # Motions -----------------------------------------------------------------

    def begin(self, motion: Motion, limits: MotionLimits) -> int:
        """Send a motion with its caps under a new transaction; return the transaction."""
        estimate = self.estimate()
        command = self._command(motion, None if estimate is None else estimate.pose.theta)
        with self._lock:
            self._txn = self._txn % 255 + 1
            txn = self._txn
            self._statuses.pop(txn, None)
            self._results.pop(txn, None)
            self._approaches.pop(txn, None)
            self._walls = {txn: int(motion.wall)} if isinstance(motion, RecalibrateMotion) else {}
            self._outbox = {txn: [
                ('motion_caps', {
                    'txn': txn,
                    'linear_speed': limits.linear_speed,
                    'angular_speed': limits.angular_speed,
                    'linear_acceleration': limits.linear_acceleration,
                    'angular_acceleration': limits.angular_acceleration,
                }),
                (command[0], {'txn': txn, **command[1]}),
            ]}
        self.resend(txn)
        return txn

    def resend(self, txn: int) -> None:
        """Send a transaction again: the board answers it, never runs it twice."""
        with self._lock:
            frames = list(self._outbox.get(txn, ()))
        for name, values in frames:
            self._send(name, values)

    def status(self, txn: int) -> Optional[MotionStatus]:
        """Return the latest status of a transaction, None before the board answers it."""
        with self._lock:
            return self._statuses.get(txn)

    def dock_result(self, txn: int) -> Optional[DockResult]:
        """Return the verdict of a docking transaction, None before the board sent it."""
        with self._lock:
            return self._results.get(txn)

    def approach_result(self, txn: int) -> Optional[ApproachResult]:
        """Return the verdict of an approach transaction, None before the board sent it."""
        with self._lock:
            return self._approaches.get(txn)

    @property
    def gripper_ranges(self) -> Dict[str, Value]:
        """Return the latest ranges the gripper's ToF sensors reported."""
        with self._lock:
            return dict(self._ranges)

    def grant(self, allowed: bool, duration: float) -> None:
        """Renew or withdraw the right to drive the current transaction."""
        with self._lock:
            txn = self._txn or 1
        field = self._catalog.message('drive_grant').field('duration')
        assert field.scale is not None
        longest = field.raw_bounds[1] * field.scale
        self._send('drive_grant', {
            'txn': txn,
            'allowed': allowed,
            'duration': min(max(duration, 0.0), longest) if allowed else 0.0,
        })

    @staticmethod
    def _command(motion: Motion, heading: Optional[float]) -> Tuple[str, Dict[str, object]]:
        if isinstance(motion, GoToMotion):
            target = motion.target
            return 'motion_goto', {
                'x': target.x, 'y': target.y, 'theta': normalize_angle(target.theta)}
        if isinstance(motion, RotateMotion):
            return 'motion_rotate', {'angle': normalize_angle(motion.angle)}
        if isinstance(motion, TranslateMotion) and motion.sensed:
            return 'motion_approach', approach_command(motion, heading)
        if isinstance(motion, TranslateMotion):
            return 'motion_translate', {'distance': motion.distance}
        if isinstance(motion, RecalibrateMotion):
            contact = motion.contact
            # The way the robot pushes, its rear first (ADR-065).
            if contact.axis is ContactAxis.X:
                direction = 'x_positive' if math.cos(contact.push) > 0.0 else 'x_negative'
            else:
                direction = 'y_positive' if math.sin(contact.push) > 0.0 else 'y_negative'
            return 'motion_dock', {
                'direction': direction, 'coordinate': contact.coordinate,
                'span_min': motion.span[0], 'span_max': motion.span[1],
            }
        raise ValueError(f'the CAN catalogue has no frame for {type(motion).__name__}')

    # Declarations ------------------------------------------------------------

    def declare(
        self, pose: Pose, bounds: Tuple[float, float, float], timeout: float, attempts: int,
    ) -> Tuple[Optional[int], str]:
        """Declare the table pose; return the revision that proves it, or None and why."""
        with self._lock:
            self._req = self._req % 255 + 1
            req = self._req
        envelope = self._catalog.message('pose_bounds')
        # Beyond what the field carries, every bound means the same on a 3 m
        # table: anywhere. Clamping there never shrinks what it says.
        largest = {
            field.name: field.raw_bounds[1] * (field.scale or 1.0)
            for field in envelope.fields if field.name != 'req'
        }
        frames: List[Tuple[str, Dict[str, object]]] = [
            ('pose_bounds', {
                'req': req,
                **{axis: min(bound, largest[axis]) for axis, bound in zip(('x', 'y', 'theta'),
                                                                          bounds)},
            }),
            ('pose_declare', {
                'req': req, 'x': pose.x, 'y': pose.y, 'theta': normalize_angle(pose.theta)}),
        ]
        for _ in range(attempts):
            for name, values in frames:
                self._send(name, values)
            with self._changed:
                if self._changed.wait_for(lambda: req in self._declared, timeout):
                    verdict, revision = self._declared.pop(req)
                    break
        else:
            return None, 'the motor board did not answer the declaration'
        if verdict != 'accepted':
            return None, f'the motor board refused the declaration: {verdict}'
        return revision, ''

    # Sending -----------------------------------------------------------------

    def _send(self, name: str, values: Mapping[str, object]) -> None:
        message = self._catalog.message(name)
        frame = Frame(message.identifier, message.encode(values))
        try:
            self._transport.send(frame)
        except OSError as error:
            with self._lock:
                if not self._send_failed:
                    self._send_failed = True
                    self._fault(f'cannot send on the CAN bus: {error}')
            return
        with self._lock:
            self._send_failed = False

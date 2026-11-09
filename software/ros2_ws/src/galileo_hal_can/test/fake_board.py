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
An in-memory bus and a motor board that speaks the CAN catalogue, for the tests.

The board follows the catalogue's descriptions the way the firmware must: a
motion needs its caps and a grant, a repeated transaction is answered and not
run twice, the grant expires on the board, a declaration rewrites only the
correction. It drives a perfect robot; what it models is the dialogue. A
docking turns to face the edge, then ends at once with the verdict the test
chose, standing where the edge would be.
"""

from __future__ import annotations

import collections
import math
import queue
import secrets
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

from galileo_can_catalog import Catalog, Value
from galileo_config.geometry import compose_pose, inverse_pose, normalize_angle, Pose
from galileo_hal_can.transport import Frame, Receiver

PERIOD = 0.02
# Distance and angle under which the fake board counts a phase as done.
DONE = 1e-3
# A motion that receives no grant within this ends stopped, expired.
FIRST_GRANT = 0.5
STALL = 0.3
MAX_APPROACH = 0.5
# The heading in contact for each pushing direction: the board backs into
# the edge with its rear face (ADR-065).
HEADINGS = {
    'x_negative': 0.0, 'x_positive': math.pi,
    'y_negative': math.pi / 2.0, 'y_positive': -math.pi / 2.0,
}


def _number(values: Dict[str, Value], name: str) -> float:
    value = values[name]
    assert isinstance(value, (int, float)) and not isinstance(value, bool)
    return float(value)


def _pose(values: Dict[str, Value]) -> Pose:
    return Pose(_number(values, 'x'), _number(values, 'y'), _number(values, 'theta'))


class Endpoint:
    """One side of the loopback bus: a transport delivering on its own thread."""

    def __init__(self, bus: 'LoopbackBus', side: str) -> None:
        self._bus = bus
        self.side = side
        self.peer: Optional['Endpoint'] = None
        self.inbox: 'queue.Queue[Frame]' = queue.Queue()
        self._running = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self, receiver: Receiver) -> None:
        """Deliver frames sent by the peer to ``receiver``."""
        self._running.set()
        self._thread = threading.Thread(target=self._deliver, args=(receiver,), daemon=True)
        self._thread.start()

    def send(self, frame: Frame) -> None:
        """Put a frame on the bus, unless the test drops it."""
        assert self.peer is not None
        with self._bus.lock:
            self._bus.log.append((self.side, frame))
            if self._bus.drop(self.side, frame):
                return
        self.peer.inbox.put(frame)

    def close(self) -> None:
        """Stop delivering."""
        self._running.clear()
        if self._thread is not None:
            self._thread.join(1.0)

    def _deliver(self, receiver: Receiver) -> None:
        while self._running.is_set():
            try:
                frame = self.inbox.get(timeout=0.05)
            except queue.Empty:
                continue
            receiver(frame)


class LoopbackBus:
    """The Pi and the board joined in memory; a test may drop frames on the way."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.log: List[Tuple[str, Frame]] = []
        self.drop: Callable[[str, Frame], bool] = lambda side, frame: False
        self.pi = Endpoint(self, 'pi')
        self.board = Endpoint(self, 'board')
        self.pi.peer, self.board.peer = self.board, self.pi

    def sent(self, catalog: Catalog, side: str, name: str) -> List[Dict[str, Value]]:
        """Return the decoded frames of one message that ``side`` sent, dropped ones included."""
        message = catalog.message(name)
        with self.lock:
            frames = [frame for who, frame in self.log
                      if who == side and frame.identifier == message.identifier]
        return [message.decode(frame.data) for frame in frames]


class FakeMotorBoard:
    """A motor board, its catalogue dialogue and a perfect robot, ticking every 20 ms."""

    def __init__(
        self, catalog: Catalog, endpoint: Endpoint,
        profile: Tuple[float, ...] = (0.4, 2.0, 0.8, 4.0, 0.01, 0.02),
        fingerprint: Optional[int] = None,
    ) -> None:
        self.catalog = catalog
        self.endpoint = endpoint
        self.profile = profile
        self.fingerprint = catalog.fingerprint if fingerprint is None else fingerprint
        self.lock = threading.RLock()
        self.silent = False
        self.blocked = False
        # What a docking ends with, and how far the robot then believes it
        # stood from the edge.
        self.dock_verdict = 'confirmed'
        # What an approach on the ToF sensors ends with (ADR-066), and the
        # last one it was asked.
        self.approach_verdict = 'stopped'
        self.approaching: Optional[Dict[str, Value]] = None
        self.dock_residual = 0.02
        self.executed: Dict[int, int] = collections.Counter()
        self.applied: Dict[int, Tuple[float, float]] = {}
        self._boot()
        self._running = threading.Event()
        self._running.set()
        endpoint.start(self._on_frame)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _boot(self) -> None:
        self.boot_id = secrets.randbelow(0xFFFE) + 1
        self.started = time.monotonic()
        self.link_open = False
        self.odom = Pose(0.0, 0.0, 0.0)
        self.map_from_odom = Pose(0.0, 0.0, 0.0)
        self.revision = 0
        self.bounds: Tuple[float, float, float] = (1.0, 1.0, 1.0)
        self._forget()

    def _forget(self) -> None:
        self.txn = 0
        self.state, self.phase, self.cause = 'idle', 'none', 'none'
        self.kind = ''
        self.dock: Optional[Dict[str, Value]] = None
        self.result: Dict[str, object] = {}
        self.target = Pose(0.0, 0.0, 0.0)
        self.remaining = (0.0, 0.0)
        self.grant_until: Optional[float] = None
        self.begun = 0.0
        self.progress_at = 0.0
        self.caps: Optional[Dict[str, Value]] = None
        self.pose_bounds: Optional[Dict[str, Value]] = None
        self.declared: Dict[int, Tuple[str, int]] = {}
        self.speed = (0.0, 0.0)

    def reboot(self) -> None:
        """Restart the board: new boot, clock from zero, everything forgotten."""
        with self.lock:
            self._boot()

    def close(self) -> None:
        """Stop the board."""
        self._running.clear()
        self._thread.join(1.0)
        self.endpoint.close()

    @property
    def table_pose(self) -> Pose:
        """Return where the board believes the robot stands on the table."""
        with self.lock:
            return compose_pose(self.map_from_odom, self.odom)

    # Frames from the Pi --------------------------------------------------------

    def _on_frame(self, frame: Frame) -> None:
        message = self.catalog.by_identifier.get(frame.identifier)
        if message is None or message.sender != 'pi':
            return
        values = message.decode(frame.data)
        with self.lock:
            handler = getattr(self, f'_on_{message.name}', None)
            if handler is not None:
                handler(values)

    def _on_link_open(self, values: Dict[str, Value]) -> None:
        verdict = 'open' if values['fingerprint'] == self.fingerprint else 'catalog_mismatch'
        self._send('link_ack', nonce=values['nonce'], boot_id=self.boot_id, verdict=verdict)
        if verdict == 'open':
            self.link_open = True
            self._forget()
            self._send_identity()

    def _on_motion_caps(self, values: Dict[str, Value]) -> None:
        self.caps = values

    def _on_motion_goto(self, values: Dict[str, Value]) -> None:
        self._begin('goto', values)

    def _on_motion_rotate(self, values: Dict[str, Value]) -> None:
        self._begin('rotate', values)

    def _on_motion_translate(self, values: Dict[str, Value]) -> None:
        self._begin('translate', values)

    def _on_motion_dock(self, values: Dict[str, Value]) -> None:
        self._begin('dock', values)

    def _on_motion_approach(self, values: Dict[str, Value]) -> None:
        self.approaching = values
        self._begin('translate', values)

    def _begin(self, kind: str, values: Dict[str, Value]) -> None:
        txn = values['txn']
        assert isinstance(txn, int)
        if txn == self.txn:
            self._send_status()
            return
        refusal = (
            'link_closed' if not self.link_open
            else 'incomplete' if self.caps is None or self.caps['txn'] != txn
            else 'busy' if self.state == 'running'
            else 'out_of_reach' if kind == 'dock' and self._approach(values) > MAX_APPROACH
            else ''
        )
        if refusal == 'busy':
            self._send('motion_status', txn=txn, state='rejected', phase='none',
                       distance_remaining=0.0, angle_remaining=0.0, cause='busy')
            return
        self.txn, self.kind, self.cause = txn, kind, refusal or 'none'
        self.grant_until, self.begun = None, time.monotonic()
        self.progress_at = self.begun
        if refusal:
            self.state = 'rejected'
            self._send_status()
            return
        assert self.caps is not None
        speed, turn = _number(self.caps, 'linear_speed'), _number(self.caps, 'angular_speed')
        self.speed = (min(speed, self.profile[0]), min(turn, self.profile[1]))
        self.applied[txn] = self.speed
        pose = self.table_pose
        if kind == 'goto':
            self.target = _pose(values)
            self.phase = 'rotate_initial'
        elif kind == 'dock':
            self.dock = values
            direction = values['direction']
            assert isinstance(direction, str)
            self.target = Pose(pose.x, pose.y, HEADINGS[direction])
            self.phase = 'face_wall'
        elif kind == 'rotate':
            angle = _number(values, 'angle')
            self.target = Pose(pose.x, pose.y, normalize_angle(pose.theta + angle))
            self.phase = 'none'
        else:
            distance = _number(values, 'distance')
            self.target = Pose(pose.x + distance * math.cos(pose.theta),
                               pose.y + distance * math.sin(pose.theta), pose.theta)
            self.phase = 'none'
        self.state = 'running'
        self.executed[txn] += 1
        self._update_remaining()
        self._send_status()

    def _on_drive_grant(self, values: Dict[str, Value]) -> None:
        if not values['allowed']:
            if self.state == 'running':
                self._end('stopped', 'revoked')
            return
        if values['txn'] == self.txn and self.state == 'running':
            self.grant_until = time.monotonic() + _number(values, 'duration')

    def _on_pose_bounds(self, values: Dict[str, Value]) -> None:
        self.pose_bounds = values

    def _on_pose_declare(self, values: Dict[str, Value]) -> None:
        req = values['req']
        assert isinstance(req, int)
        if req not in self.declared:
            verdict = (
                'link_closed' if not self.link_open
                else 'incomplete' if self.pose_bounds is None or self.pose_bounds['req'] != req
                else 'moving' if self.state == 'running' else 'accepted'
            )
            if verdict == 'accepted':
                assert self.pose_bounds is not None
                self.map_from_odom = compose_pose(_pose(values), inverse_pose(self.odom))
                envelope = _pose(self.pose_bounds)
                self.bounds = (envelope.x, envelope.y, envelope.theta)
                self.revision += 1
                self._send_correction()
            self.declared[req] = (verdict, self.revision)
        verdict, revision = self.declared[req]
        self._send('pose_declared', req=req, verdict=verdict, revision=revision)

    def _approach(self, values: Dict[str, Value]) -> float:
        """Return the believed distance to the edge of a docking."""
        pose = self.table_pose
        direction = values['direction']
        assert isinstance(direction, str)
        across = pose.x if direction.startswith('x') else pose.y
        sign = 1.0 if direction.endswith('positive') else -1.0
        return max(0.0, (_number(values, 'coordinate') - across) * sign)

    def _conclude_approach(self) -> None:
        """Stop where the drive took the robot, then report the verdict the test chose."""
        self.result = {'txn': self.txn, 'verdict': self.approach_verdict,
                       'revision': self.revision, 'residual': 0.0,
                       'rows': {'low', 'middle', 'high'}}
        self._send('approach_result', **self.result)
        self.remaining = (0.0, 0.0)
        self._end('concluded', 'none')

    def _conclude_dock(self) -> None:
        """Stand at the edge, then report the verdict the test chose."""
        assert self.dock is not None
        direction = self.dock['direction']
        assert isinstance(direction, str)
        coordinate = _number(self.dock, 'coordinate')
        # Where the robot believes it stopped: the residual short of the edge.
        sign = 1.0 if direction.endswith('positive') else -1.0
        believed = self.table_pose
        stop = coordinate - sign * self.dock_residual
        believed = (Pose(stop, believed.y, believed.theta) if direction.startswith('x')
                    else Pose(believed.x, stop, believed.theta))
        self.map_from_odom = compose_pose(believed, inverse_pose(self.odom))
        if self.dock_verdict in ('confirmed', 'inferred'):
            corrected = (Pose(coordinate, believed.y, HEADINGS[direction])
                         if direction.startswith('x')
                         else Pose(believed.x, coordinate, HEADINGS[direction]))
            self.map_from_odom = compose_pose(corrected, inverse_pose(self.odom))
            self.revision += 1
            self._send_correction()
        self.result = {'txn': self.txn, 'verdict': self.dock_verdict, 'revision': self.revision,
                       'normal_residual': -sign * self.dock_residual, 'heading_residual': 0.0}
        self._send('dock_result', **self.result)
        self.remaining = (0.0, 0.0)
        self._end('concluded', 'none')

    # The robot -----------------------------------------------------------------

    def _loop(self) -> None:
        tick = 0
        while self._running.is_set():
            time.sleep(PERIOD)
            tick += 1
            with self.lock:
                self._drive()
                self._send_estimate()
                if tick % 5 == 0:
                    self._send('motors_heartbeat', boot_id=self.boot_id, uptime_ms=self._ms(),
                               status={'link_open', 'left_motor_online',
                                       'right_motor_online', 'imu_ok'} if self.link_open
                               else {'left_motor_online', 'right_motor_online', 'imu_ok'})
                    if self.state == 'concluded':
                        self._send('approach_result' if 'rows' in self.result else 'dock_result',
                                   **self.result)
                    self._send_status()
                if tick % 25 == 0:
                    self._send_correction()
                if tick % 50 == 0:
                    self._send_identity()

    def _drive(self) -> None:
        if self.state != 'running':
            return
        now = time.monotonic()
        if self.grant_until is None:
            if now - self.begun > FIRST_GRANT:
                self._end('stopped', 'expired')
            return
        if now > self.grant_until:
            self._end('stopped', 'expired')
            return
        if self.blocked:
            if now - self.progress_at > STALL:
                self._end('blocked', 'none')
            return
        self.progress_at = now
        speed, turn = self.speed
        pose = self.table_pose
        if self.kind == 'goto' and self.phase == 'translate':
            step = min(speed * PERIOD, math.hypot(self.target.x - pose.x, self.target.y - pose.y))
            self.odom = Pose(self.odom.x + step * math.cos(self.odom.theta),
                             self.odom.y + step * math.sin(self.odom.theta), self.odom.theta)
        elif self.kind == 'translate':
            step = min(speed * PERIOD, abs(self.remaining[0]))
            step = math.copysign(step, self.remaining[0])
            self.odom = Pose(self.odom.x + step * math.cos(self.odom.theta),
                             self.odom.y + step * math.sin(self.odom.theta), self.odom.theta)
        else:
            error = self._heading_error()
            step = math.copysign(min(turn * PERIOD, abs(error)), error)
            self.odom = Pose(self.odom.x, self.odom.y, normalize_angle(self.odom.theta + step))
        self._update_remaining()
        distance, angle = self.remaining
        # A turn ends on its angle, a drive on its distance.
        turning = self.kind == 'rotate' or self.phase in ('rotate_initial', 'rotate_final')
        turning = turning or self.kind == 'dock'
        if abs(angle if turning else distance) < DONE:
            if self.kind == 'dock':
                self._conclude_dock()
                return
            if self.kind == 'goto' and self.phase == 'rotate_initial':
                self.phase = 'translate'
            elif self.kind == 'goto' and self.phase == 'translate':
                self.phase = 'rotate_final'
            elif self.approaching is not None and self.approaching['txn'] == self.txn:
                self._conclude_approach()
                return
            else:
                self._end('succeeded', 'none')
            self._update_remaining()

    def _heading_error(self) -> float:
        pose = self.table_pose
        if self.kind == 'goto' and self.phase == 'rotate_initial':
            bearing = math.atan2(self.target.y - pose.y, self.target.x - pose.x)
            if math.hypot(self.target.x - pose.x, self.target.y - pose.y) < DONE:
                return 0.0
            return normalize_angle(bearing - pose.theta)
        return normalize_angle(self.target.theta - pose.theta)

    def _update_remaining(self) -> None:
        pose = self.table_pose
        distance = math.hypot(self.target.x - pose.x, self.target.y - pose.y)
        if self.kind == 'translate':
            ahead = ((self.target.x - pose.x) * math.cos(pose.theta)
                     + (self.target.y - pose.y) * math.sin(pose.theta))
            self.remaining = (math.copysign(distance, ahead), 0.0)
        elif self.kind == 'goto' and self.phase == 'translate':
            self.remaining = (distance, 0.0)
        elif self.kind == 'goto' and self.phase == 'rotate_initial':
            self.remaining = (distance, self._heading_error())
        else:
            self.remaining = (0.0, self._heading_error())

    def _end(self, state: str, cause: str) -> None:
        self.state, self.cause = state, cause
        self._send_status()

    # Frames to the Pi ----------------------------------------------------------

    def _ms(self) -> int:
        return int((time.monotonic() - self.started) * 1000.0)

    def _send(self, name: str, **values: object) -> None:
        if self.silent:
            return
        message = self.catalog.message(name)
        self.endpoint.send(Frame(message.identifier, message.encode(values)))

    def _send_status(self) -> None:
        self._send('motion_status', txn=self.txn, state=self.state, phase=self.phase,
                   distance_remaining=self.remaining[0], angle_remaining=self.remaining[1],
                   cause=self.cause)

    def _send_correction(self) -> None:
        pose = self.map_from_odom
        self._send('correction', revision=self.revision, x=pose.x, y=pose.y, theta=pose.theta)

    def _send_identity(self) -> None:
        self._send('motors_identity', fingerprint=self.fingerprint, firmware_build=0x1234)
        linear, angular, acceleration, turn, distance, angle = self.profile
        self._send('motors_profile', linear_speed=linear, angular_speed=angular,
                   linear_acceleration=acceleration, angular_acceleration=turn,
                   distance_tolerance=distance, angle_tolerance=angle)
        self._send('motors_docking', max_approach=MAX_APPROACH)
        self._send('motors_stall', window=STALL)
        self._send('motors_health', failures=set(), warnings={'left_encoder'}, battery=24.2,
                   imu_temperature=31.0)

    def _send_estimate(self) -> None:
        stamp = self._ms() & 0xFFFF
        moving = self.state == 'running' and self.grant_until is not None
        self._send('estimate_pose', stamp_ms=stamp, x=self.odom.x, y=self.odom.y,
                   theta=self.odom.theta)
        self._send('estimate_twist', stamp_ms=stamp, linear=self.speed[0] if moving else 0.0,
                   angular=0.0, revision=self.revision)
        x, y, theta = self.bounds
        self._send('estimate_bounds', stamp_ms=stamp, x=x, y=y, theta=theta)
        self._send('estimate_sigma', stamp_ms=stamp, x=0.002, y=0.002, theta=0.001)

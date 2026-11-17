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
The actuator board seen through the CAN catalogue: link, set-points, measures (ADR-069).

Protocol state only, without ROS, like :mod:`galileo_hal_can.board` for the
motor board. Frames arrive on the transport's thread, calls come from the
actuator node's executor, one lock between them.

Every command is a set-point: a repeated one changes nothing on the board.
So the Pi sends a set-point again, at most every ``RESEND_PERIOD``, while
the board's state frames do not echo it, and repeats ``vacuum_set`` every
``VACUUM_PERIOD``, which is also its liveness: the board closes the link
and holds everything after half a second without it. A board that goes
silent, restarts or closes the link is lost; :meth:`ActuatorBoard.check`
says so, and nothing is commanded on it any more.
"""

from __future__ import annotations

from dataclasses import dataclass
import secrets
import threading
import time
from typing import Callable, Dict, FrozenSet, List, Mapping, Optional, Tuple

from galileo_can_catalog import Catalog, CodecError, Value
from galileo_hal_can.transport import Frame, Transport


NODE = 'actuators'
CIRCUITS = ('low_left', 'low_right', 'middle_left', 'middle_right', 'high_left', 'high_right')
MODES = ('release', 'hold', 'suction')
# The catalogue's vacuum_set period, which the board's liveness counts on.
VACUUM_PERIOD = 0.1
RESEND_PERIOD = 0.1

Values = Mapping[str, Value]


class LinkError(RuntimeError):
    """The actuator board did not open the link."""


class BoardLost(RuntimeError):
    """The actuator board went silent, restarted or closed the link: nothing it holds is known."""


@dataclass(frozen=True)
class Identity:
    """Who answered the link: boot, catalogue and firmware build."""

    boot_id: int
    fingerprint: int
    firmware_build: int


@dataclass(frozen=True)
class Axis:
    """The last state frame of the lift or the plate."""

    position: float
    target: float
    status: FrozenSet[str]
    received: float


def circuit_mode(value: float) -> str:
    """
    Return the mode of a circuit set to ``value``, 0 to 1 (robot.yaml, ADR-068).

    The thresholds are the simulation's (galileo_simulation's Suction): below
    a quarter it releases, from three quarters it sucks, holds in between.
    """
    if value >= 0.75:
        return 'suction'
    if value >= 0.25:
        return 'hold'
    return 'release'


def _integer(values: Values, name: str) -> int:
    value = values[name]
    assert isinstance(value, int) and not isinstance(value, bool)
    return value


def _number(values: Values, name: str) -> float:
    value = values[name]
    assert isinstance(value, (int, float)) and not isinstance(value, bool)
    return float(value)


def _flags(values: Values, name: str) -> FrozenSet[str]:
    value = values[name]
    assert isinstance(value, frozenset)
    return value


class ActuatorBoard:
    """Everything the Pi knows of the actuator board, and every frame it sends it."""

    def __init__(self, catalog: Catalog, transport: Transport) -> None:
        self._catalog = catalog
        self._transport = transport
        self._lock = threading.Lock()
        self._changed = threading.Condition(self._lock)
        self._nonce = secrets.randbelow(0xFFFF) + 1
        # Link
        self._verdict: Optional[str] = None
        self._acknowledged_boot: Optional[int] = None
        self._identity: Optional[Identity] = None
        self._boot_id: Optional[int] = None
        self._lost: Optional[str] = None
        # Liveness
        self._heartbeat_at: Optional[float] = None
        self._status: FrozenSet[str] = frozenset()
        self._health: Dict[str, Value] = {}
        # State
        self._axes: Dict[str, Axis] = {}
        self._applied: Dict[str, str] = {}
        # Set-points: what the Pi commanded, and when it last sent each.
        self._lift: Optional[float] = None
        # Homings asked for since the link opened, as lift_target counts them,
        # and the count the board last echoed.
        self._homings = 0
        self._homings_echoed = 0
        self._plate: Optional[float] = None
        self._circuits: Dict[str, str] = dict.fromkeys(CIRCUITS, 'release')
        self._sent: Dict[str, float] = {}
        self._handlers: Dict[str, Callable[[Values, float], None]] = {
            'actuators_link_ack': self._on_link_ack,
            'actuators_identity': self._on_identity,
            'actuators_heartbeat': self._on_heartbeat,
            'actuators_health': self._on_health,
            'lift_state': self._on_lift_state,
            'plate_state': self._on_axis('plate', 'angle'),
            'vacuum_state': self._on_vacuum_state,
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
            return
        handler = self._handlers.get(message.name)
        if handler is None:
            return
        with self._changed:
            handler(values, now)
            self._changed.notify_all()

    def _on_link_ack(self, values: Values, now: float) -> None:
        if _integer(values, 'nonce') == self._nonce:
            value = values['verdict']
            assert isinstance(value, str)
            self._verdict = value
            self._acknowledged_boot = _integer(values, 'boot_id')

    def _on_identity(self, values: Values, now: float) -> None:
        if self._acknowledged_boot is not None:
            self._identity = Identity(
                self._acknowledged_boot,
                _integer(values, 'fingerprint'),
                _integer(values, 'firmware_build'),
            )

    def _on_heartbeat(self, values: Values, now: float) -> None:
        boot_id = _integer(values, 'boot_id')
        self._status = _flags(values, 'status')
        self._heartbeat_at = now
        if self._boot_id is None or self._lost is not None:
            return
        if boot_id != self._boot_id:
            self._lost = ('the actuator board restarted: the lift is no longer homed and '
                          'every circuit vented; restart its node')
        elif 'link_open' not in self._status:
            self._lost = ('the actuator board closed the link (no vacuum_set from the Pi): '
                          'everything holds where it is; restart its node')

    def _on_health(self, values: Values, now: float) -> None:
        self._health = dict(values)

    def _on_axis(self, axis: str, field: str) -> Callable[[Values, float], None]:
        def take(values: Values, now: float) -> None:
            self._axes[axis] = Axis(
                _number(values, field), _number(values, 'target'), _flags(values, 'status'), now,
            )
        return take

    def _on_lift_state(self, values: Values, now: float) -> None:
        self._on_axis('lift', 'position')(values, now)
        self._homings_echoed = _integer(values, 'home')

    def _on_vacuum_state(self, values: Values, now: float) -> None:
        for name in CIRCUITS:
            value = values[name]
            assert isinstance(value, str)
            self._applied[name] = value

    # Link -----------------------------------------------------------------

    def open_link(self, timeout: float, retry: float) -> Identity:
        """Open the link and wait for the board's identity; LinkError if not."""
        deadline = time.monotonic() + timeout
        request = {'nonce': self._nonce, 'fingerprint': self._catalog.fingerprint}
        while True:
            self._send('actuators_link_open', request)
            with self._changed:
                self._changed.wait_for(lambda: self._verdict is not None, retry)
                verdict = self._verdict
            if verdict is not None:
                break
            if time.monotonic() >= deadline:
                raise LinkError('the actuator board did not answer actuators_link_open')
        if verdict != 'open':
            raise LinkError(f'the actuator board refused the link: {verdict}')
        with self._changed:
            ready = self._changed.wait_for(
                lambda: self._identity is not None, max(0.0, deadline - time.monotonic()))
            identity = self._identity
            if not ready or identity is None:
                raise LinkError('the actuator board opened the link without its identity')
            if identity.fingerprint != self._catalog.fingerprint:
                raise LinkError(
                    f'the actuator board runs catalogue 0x{identity.fingerprint:08X}, '
                    f'the Pi 0x{self._catalog.fingerprint:08X}')
            self._boot_id = identity.boot_id
            self._heartbeat_at = time.monotonic()
        # The board vented every circuit when the link opened, as the Pi believes.
        self._send_vacuum(time.monotonic())
        return identity

    def check(self, now: float, heartbeat_timeout: float) -> Optional[str]:
        """Return why the board is lost, or None while it answers."""
        with self._lock:
            if (self._lost is None and self._heartbeat_at is not None
                    and now - self._heartbeat_at > heartbeat_timeout):
                self._lost = (f'the actuator board is silent: no heartbeat for '
                              f'{now - self._heartbeat_at:.2f} s')
            return self._lost

    @property
    def health(self) -> Dict[str, Value]:
        """Return the board's latest self-test verdicts and supplies."""
        with self._lock:
            return dict(self._health)

    @property
    def status(self) -> FrozenSet[str]:
        """Return the flags of the board's latest heartbeat."""
        with self._lock:
            return self._status

    # Set-points -------------------------------------------------------------

    def lift_to(self, position: float, home: bool = False) -> None:
        """
        Send the lift toward ``position``, metres above its bottom switch.

        With ``home``, the board forgets its zero and homes again on its
        switch on the way, whether or not it was homed.
        """
        with self._lock:
            self._lift = position
            if home:
                # Zero is the count of a Pi that asked for none.
                self._homings = self._homings % 255 + 1
            values = {'position': position, 'home': self._homings}
        self._send('lift_target', values)
        with self._lock:
            self._sent['lift'] = time.monotonic()

    def plate_to(self, angle: float) -> None:
        """Turn the plate toward ``angle``, radians."""
        with self._lock:
            self._plate = angle
        self._send('plate_target', {'angle': angle})
        with self._lock:
            self._sent['plate'] = time.monotonic()

    def circuit(self, name: str, mode: str) -> None:
        """Set one suction circuit, sent at once with the five others."""
        if name not in CIRCUITS or mode not in MODES:
            raise ValueError(f'no circuit {name!r} in mode {mode!r}')
        with self._lock:
            self._circuits[name] = mode
        self._send_vacuum(time.monotonic())

    def lift_homing(self) -> bool:
        """Return whether a homing the Pi asked for is not over: not taken yet, or running."""
        with self._lock:
            lift = self._axes.get('lift')
            if self._homings != self._homings_echoed:
                return True
            return lift is not None and 'homing' in lift.status

    def lift(self) -> Optional[Axis]:
        """Return the lift's last state, or None before the first."""
        with self._lock:
            return self._axes.get('lift')

    def plate(self) -> Optional[Axis]:
        """Return the plate's last state, or None before the first."""
        with self._lock:
            return self._axes.get('plate')

    def applied(self) -> Dict[str, str]:
        """Return the mode each circuit applies, as the board last said."""
        with self._lock:
            return dict(self._applied)

    def update(self, now: float) -> None:
        """Repeat vacuum_set, and any set-point the board does not echo yet."""
        with self._lock:
            if self._boot_id is None or self._lost is not None:
                return
            vacuum_due = now - self._sent.get('vacuum', -1e9) >= VACUUM_PERIOD
            resend: List[Tuple[str, Dict[str, object]]] = []
            lift, plate = self._axes.get('lift'), self._axes.get('plate')
            if (self._lift is not None and now - self._sent.get('lift', -1e9) >= RESEND_PERIOD
                    and self._lift_unechoed(lift)):
                resend.append(('lift_target', {'position': self._lift, 'home': self._homings}))
                self._sent['lift'] = now
            if (self._plate is not None and now - self._sent.get('plate', -1e9) >= RESEND_PERIOD
                    and (plate is None or not self._echoes('plate_state', 'target',
                                                           plate.target, self._plate))):
                resend.append(('plate_target', {'angle': self._plate}))
                self._sent['plate'] = now
        for name, values in resend:
            self._send(name, values)
        if vacuum_due:
            self._send_vacuum(now)

    def _lift_unechoed(self, lift: Optional[Axis]) -> bool:
        # Homing, the board does not echo yet; at fault, only a new set-point
        # from the HAL tries again, not this repetition.
        if lift is None or self._homings != self._homings_echoed:
            return True
        if lift.status & {'homing', 'fault'}:
            return False
        assert self._lift is not None
        return not ('homed' in lift.status
                    and self._echoes('lift_state', 'target', lift.target, self._lift))

    def _echoes(self, message: str, field: str, echoed: float, commanded: float) -> bool:
        # Both sides quantize alike: the echo is the set-point as the wire carries it.
        wire = self._catalog.message(message).field(field)
        return wire.to_raw(echoed) == wire.to_raw(commanded)

    def _send_vacuum(self, now: float) -> None:
        with self._lock:
            values = dict(self._circuits)
            self._sent['vacuum'] = now
        self._send('vacuum_set', values)

    def _send(self, name: str, values: Mapping[str, object]) -> None:
        message = self._catalog.message(name)
        try:
            self._transport.send(Frame(message.identifier, message.encode(values)))
        except OSError as error:
            with self._lock:
                if self._lost is None and self._boot_id is not None:
                    self._lost = f'cannot send on the CAN bus: {error}'

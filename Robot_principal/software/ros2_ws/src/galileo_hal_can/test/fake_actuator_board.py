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
An actuator board that speaks the CAN catalogue in memory, for the tests (ADR-069).

It follows the catalogue's descriptions the way the firmware must: the link
opens only to the same catalogue, set-points are refused while it is
closed, a lift homes before it is measured, the state frames echo the
set-points, and the link closes when vacuum_set stops. Its mechanisms are
perfect: the lift and the plate are where they were told after their travel.
"""

from __future__ import annotations

import secrets
import threading
import time
from typing import Dict, Optional

from fake_board import Endpoint
from galileo_can_catalog import Catalog, Value
from galileo_hal_can.actuator_board import CIRCUITS
from galileo_hal_can.transport import Frame

PERIOD = 0.01
LINK_TIMEOUT = 0.5
HOMING = 0.2
SPEED = {'lift': 0.05, 'plate': 3.0}


class FakeActuatorBoard:
    """An actuator board ticking every 10 ms."""

    def __init__(self, catalog: Catalog, endpoint: Endpoint,
                 fingerprint: Optional[int] = None) -> None:
        self.catalog = catalog
        self.endpoint = endpoint
        self.fingerprint = catalog.fingerprint if fingerprint is None else fingerprint
        self.lock = threading.RLock()
        self.silent = False
        # A command the test makes the board miss once, by message name.
        self.deaf_once: Dict[str, int] = {}
        self.received: Dict[str, int] = {}
        self.switch_fault = False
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
        self.last_pi = 0.0
        self.homed = False
        self.homing_until: Optional[float] = None
        self.lift = 0.0
        self.lift_target: Optional[float] = None
        self.homings = 0
        self.plate = 0.4
        self.plate_target: Optional[float] = None
        self.modes = dict.fromkeys(CIRCUITS, 'release')

    def reboot(self) -> None:
        """Restart the board: new boot, lift unhomed, circuits vented."""
        with self.lock:
            self._boot()

    def close(self) -> None:
        """Stop the board."""
        self._running.clear()
        self._thread.join(1.0)
        self.endpoint.close()

    def _send(self, name: str, values: Dict[str, object]) -> None:
        message = self.catalog.message(name)
        self.endpoint.send(Frame(message.identifier, message.encode(values)))

    def _on_frame(self, frame: Frame) -> None:
        message = self.catalog.by_identifier.get(frame.identifier)
        if message is None or message.node != 'actuators' or message.sender != 'pi':
            return
        values = message.decode(frame.data)
        with self.lock:
            if self.deaf_once.get(message.name, 0) > 0:
                self.deaf_once[message.name] -= 1
                return
            self.received[message.name] = self.received.get(message.name, 0) + 1
            getattr(self, '_on_' + message.name)(values)

    def _on_actuators_link_open(self, values: Dict[str, Value]) -> None:
        self.link_open = values['fingerprint'] == self.fingerprint
        self.last_pi = time.monotonic()
        self.lift_target = self.lift if self.homed else None
        self.homings = 0
        self.modes = dict.fromkeys(CIRCUITS, 'release')
        self._send('actuators_link_ack', {
            'nonce': values['nonce'], 'boot_id': self.boot_id,
            'verdict': 'open' if self.link_open else 'catalog_mismatch'})
        if self.link_open:
            self._send('actuators_identity',
                       {'fingerprint': self.fingerprint, 'firmware_build': 0x1234})

    def _on_lift_target(self, values: Dict[str, Value]) -> None:
        if not self.link_open:
            return
        position = values['position']
        assert isinstance(position, float)
        self.lift_target = position
        home = values['home']
        assert isinstance(home, int)
        if home != self.homings:
            # Asked to forget its zero: it homes again.
            self.homings = home
            if self.homing_until is None:
                self.homed = False
        if not self.homed and self.homing_until is None and not self.switch_fault:
            self.homing_until = time.monotonic() + HOMING

    def _on_plate_target(self, values: Dict[str, Value]) -> None:
        if self.link_open:
            angle = values['angle']
            assert isinstance(angle, float)
            self.plate_target = angle

    def _on_vacuum_set(self, values: Dict[str, Value]) -> None:
        if self.link_open:
            self.last_pi = time.monotonic()
            self.modes = {name: str(values[name]) for name in CIRCUITS}

    def _loop(self) -> None:
        tick = 0
        while self._running.is_set():
            time.sleep(PERIOD)
            tick += 1
            with self.lock:
                self._step(PERIOD)
                if not self.silent:
                    self._report(tick)

    def _step(self, dt: float) -> None:
        now = time.monotonic()
        if self.link_open and now - self.last_pi > LINK_TIMEOUT:
            self.link_open = False
            self.modes = {name: 'hold' if mode == 'suction' else mode
                          for name, mode in self.modes.items()}
            self.lift_target = self.lift if self.homed else None
        if self.homing_until is not None and now >= self.homing_until:
            self.homing_until = None
            self.homed = True
            self.lift = 0.0
        if self.homed and self.lift_target is not None:
            self.lift = _toward(self.lift, self.lift_target, SPEED['lift'] * dt)
        if self.plate_target is not None:
            self.plate = _toward(self.plate, self.plate_target, SPEED['plate'] * dt)

    def _report(self, tick: int) -> None:
        homing = self.homing_until is not None
        lift_status = {'homed'} if self.homed else set()
        if homing:
            lift_status.add('homing')
        if self.switch_fault:
            lift_status.add('fault')
        if self.homed and self.lift_target is not None and self.lift != self.lift_target:
            lift_status.add('moving')
        self._send('lift_state', {
            'position': self.lift if self.homed else 0.0,
            'target': (self.lift_target or 0.0) if self.homed else 0.0,
            'status': frozenset(lift_status), 'home': self.homings})
        target = self.plate if self.plate_target is None else self.plate_target
        plate_status = {'online'} | ({'torque'} if self.plate_target is not None else set())
        self._send('plate_state', {
            'angle': self.plate, 'target': target, 'status': frozenset(plate_status)})
        if tick % 10 == 0:
            status = {'lift_driver_online', 'plate_online'}
            if self.link_open:
                status.add('link_open')
            if self.homed:
                status.add('lift_homed')
            self._send('actuators_heartbeat', {
                'boot_id': self.boot_id,
                'uptime_ms': int((time.monotonic() - self.started) * 1000) & 0xFFFFFFFF,
                'status': frozenset(status)})
            self._send('vacuum_state', dict(self.modes))


def _toward(value: float, target: float, step: float) -> float:
    if abs(target - value) <= step:
        return target
    return value + step if target > value else value - step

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
The HAL over the CAN backend, against the motor board firmware on a vcan interface (ADR-051).

On the other end of the bus is no imitation: lib/core of the G473 firmware,
compiled for the PC (motors_host) and driving the simulated robot of its own
scenario tests in real time. Skipped when the interface or the executable is
missing:

    sudo modprobe vcan
    sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
    cmake --preset host && cmake --build --preset host --target motors_host

(from software/firmware/motors_g473). GALILEO_VCAN names another interface,
GALILEO_MOTORS_HOST another executable.
"""

import math
import os
from pathlib import Path
import socket
import subprocess
import threading
import time
from typing import Any, Callable, Iterator, List, Optional, Tuple

from galileo_can_catalog import Catalog
from galileo_hal_can.backend import CanBackend, socketcan
from galileo_hal_can.configuration import CanSettings
from galileo_hal_can.transport import Transport
from galileo_hal_contract_tests import ContractProbe, run_motion_contract
from galileo_interfaces.action import GoToPose, Translate
from galileo_interfaces.msg import HalStatus, MotionOutcome
from hal_harness import arguments, Harness, START
import pytest
import rclpy


CHANNEL = os.environ.get('GALILEO_VCAN', 'vcan0')
FIRMWARE = Path(os.environ.get(
    'GALILEO_MOTORS_HOST',
    Path(__file__).resolve().parents[4]
    / 'firmware' / 'motors_g473' / 'build' / 'host' / 'host' / 'motors_host',
))
# The board's motion law brakes towards the edge of its tolerances, and the
# robot settles a little beyond once stopped; how much depends on where in the
# 20 ms control period the first grant landed.
SETTLING = 0.002
ANGLE_SETTLING = 0.005
# The firmware's table pose may differ from the simulated robot's by its
# odometry error over one motion (gyro bias, caster geometry).
TRUTH_TOLERANCE = 0.02
# A start with room ahead for the contract's runs (one metre along +x).
CONTRACT_START = (0.4, 1.0, 0.0)


def _missing() -> Optional[str]:
    if not hasattr(socket, 'AF_CAN'):
        return 'SocketCAN needs Linux'
    if not Path('/sys/class/net', CHANNEL).exists():
        return f'no {CHANNEL} interface (modprobe vcan, then ip link add)'
    if not FIRMWARE.is_file():
        return f'no firmware executable {FIRMWARE} (cmake --build --preset host)'
    return None


pytestmark = pytest.mark.skipif(_missing() is not None, reason=str(_missing()))


def _verdict(item: str, verdict: str) -> Callable[[str], bool]:
    return lambda line: line.startswith(item) and verdict in line


class Firmware:
    """The board firmware on the PC: its console is the process's stdin and stdout."""

    def __init__(self, boot_id: int) -> None:
        self.boot_id = boot_id
        self.process = subprocess.Popen(
            [str(FIRMWARE), '--channel', CHANNEL, '--boot-id', hex(boot_id)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1,
        )
        self.lines: List[str] = []
        self._lock = threading.Lock()
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()
        # Both drive motors answer: until then the board refuses to drive.
        for side in ('MKS_LEFT', 'MKS_RIGHT'):
            self.wait_printed(_verdict(side, 'PASS'), f'{side} online')

    def _read(self) -> None:
        assert self.process.stdout is not None
        for line in self.process.stdout:
            with self._lock:
                self.lines.append(line.rstrip())

    def printed(self, text: str) -> bool:
        """Return whether the console printed a line containing ``text``."""
        with self._lock:
            return any(text in line for line in self.lines)

    def wait_printed(self, match: Callable[[str], bool], label: str, start: int = 0,
                     timeout: float = 3.0) -> str:
        """Return the first console line from ``start`` on that ``match`` accepts."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                for line in self.lines[start:]:
                    if match(line):
                        return line
            if self.process.poll() is not None:
                break
            time.sleep(0.01)
        raise AssertionError(f'the firmware never printed {label}: {self.lines[-20:]}')

    def truth(self) -> Tuple[float, float, float]:
        """Return where the simulated robot really is, on the table of the declared START."""
        with self._lock:
            start = len(self.lines)
        assert self.process.stdin is not None
        self.process.stdin.write('host truth\n')
        self.process.stdin.flush()
        line = self.wait_printed(lambda text: text.startswith('truth '), 'the truth', start)
        x, y, theta = (float(item.split('=')[1]) for item in line.split()[1:])
        # The robot boots at the origin of its odometry, which the HAL declared at START.
        cos, sin = math.cos(START[2]), math.sin(START[2])
        return (START[0] + cos * x - sin * y, START[1] + sin * x + cos * y, START[2] + theta)

    def stop(self) -> None:
        """Stop the board as a power cut would: nothing more on the bus."""
        self.process.kill()
        self.process.wait(2.0)
        self._reader.join(1.0)


class Rig:
    """The firmware on the bus, and the HAL linked to it over SocketCAN."""

    def __init__(self) -> None:
        self.firmware = Firmware(0x1111)
        self._transports: List[Transport] = []
        self.harness = Harness(CanBackend(self._socketcan))

    def _socketcan(self, settings: CanSettings, catalog: Catalog) -> Transport:
        transport = socketcan(settings, catalog)
        self._transports.append(transport)
        return transport

    def close(self) -> None:
        self.harness.close()
        for transport in self._transports:
            transport.close()
        self.firmware.stop()


@pytest.fixture
def rig() -> Iterator[Rig]:
    rclpy.init(args=arguments(**{'can.channel': CHANNEL}))
    subject: Optional[Rig] = None
    try:
        subject = Rig()
        subject.harness.ready()
        yield subject
    finally:
        if subject is not None:
            subject.close()
        rclpy.shutdown()


def _angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def _start(rig: Rig, client: Any, goal: Any, feedback: Optional[Callable[[Any], None]] = None
           ) -> Any:
    handle = rig.harness.result(client.send_goal_async(goal, feedback_callback=feedback))
    assert handle.accepted
    return handle


def _still(rig: Rig) -> None:
    """Check the simulated robot no longer moves."""
    before = rig.firmware.truth()
    time.sleep(0.3)
    after = rig.firmware.truth()
    assert math.hypot(after[0] - before[0], after[1] - before[1]) < 1e-3
    assert abs(_angle(after[2] - before[2])) < 1e-3


def test_the_link_opens_and_the_start_pose_is_declared(rig: Rig) -> None:
    """The firmware accepts the catalogue, then the declared start becomes its table pose."""
    assert rig.firmware.printed('pi link open')
    harness = rig.harness
    harness.wait_for(lambda: bool(harness.states), 'a pose')
    state = harness.states[-1]
    assert state.correction_revision == 1 and state.valid
    assert (state.pose.x, state.pose.y) == pytest.approx(START[:2], abs=1e-3)
    assert _angle(state.pose.theta - START[2]) == pytest.approx(0.0, abs=1e-3)
    assert harness.status is not None and harness.status.backend == 'can'


def test_a_goto_runs_its_three_phases_on_the_firmware(rig: Rig) -> None:
    """Rotate, drive, rotate: the board's phases reach the action, the robot its target."""
    phases: List[int] = []

    def on_feedback(message: Any) -> None:
        phase = message.feedback.phase
        if not phases or phases[-1] != phase:
            phases.append(phase)

    goal = GoToPose.Goal()
    goal.target.x, goal.target.y, goal.target.theta = 0.8, 1.2, 0.0
    handle = _start(rig, rig.harness.goto, goal, on_feedback)
    result = rig.harness.result(handle.get_result_async(), timeout=15.0).result
    assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail
    assert phases == [GoToPose.Feedback.PHASE_ROTATE_INIT, GoToPose.Feedback.PHASE_TRANSLATE,
                      GoToPose.Feedback.PHASE_ROTATE_FINAL]
    # Arrived within the tolerances the board announced in its profile.
    distance, angle = rig.harness.backend.distance_tolerance, rig.harness.backend.angle_tolerance
    state = rig.harness.states[-1]
    assert math.hypot(state.pose.x - 0.8, state.pose.y - 1.2) <= distance + SETTLING
    assert abs(_angle(state.pose.theta)) <= angle + ANGLE_SETTLING
    x, y, theta = rig.firmware.truth()
    assert math.hypot(x - 0.8, y - 1.2) <= distance + SETTLING + TRUTH_TOLERANCE
    assert abs(_angle(theta)) <= angle + ANGLE_SETTLING + TRUTH_TOLERANCE


def test_the_right_to_drive_expires_when_the_hal_falls_silent(rig: Rig) -> None:
    """No renewal reaches the board: it stops on its own, and the HAL reads a lost link."""
    goal = Translate.Goal()
    goal.distance = -1.0
    handle = _start(rig, rig.harness.translate, goal)
    time.sleep(0.4)
    # From here on the HAL sends nothing to the board, as if it had hung.
    rig.harness.backend.grant = lambda *arguments: None  # type: ignore[method-assign]
    result = rig.harness.result(handle.get_result_async()).result
    assert result.outcome.code == MotionOutcome.TRANSPORT_LOST, result.outcome.detail
    assert 'expired' in result.outcome.detail
    assert rig.firmware.printed('lease expired: motion cancelled')
    _still(rig)


def test_an_emergency_stop_stops_the_firmware(rig: Rig) -> None:
    """The withdrawn grant stops the board at once, whatever the motion."""
    goal = Translate.Goal()
    goal.distance = -1.0
    handle = _start(rig, rig.harness.translate, goal)
    time.sleep(0.4)
    rig.harness.call_estop(True)
    result = rig.harness.result(handle.get_result_async()).result
    assert result.outcome.code == MotionOutcome.ESTOPPED
    _still(rig)
    rig.harness.call_estop(False)


def test_a_restarted_board_is_detected_by_its_boot_id(rig: Rig) -> None:
    """A board that comes back has forgotten everything: the HAL faults until restarted."""
    rig.firmware.stop()
    rig.firmware = Firmware(0x2222)
    rig.harness.wait_for(
        lambda: rig.harness.in_state(HalStatus.FAULT) and rig.harness.status is not None
        and 'restarted' in rig.harness.status.detail,
        'the restart fault',
    )
    rig.harness.call_estop(True)
    rig.harness.call_estop(False)
    time.sleep(0.2)
    assert rig.harness.in_state(HalStatus.FAULT)


def test_the_shared_hal_contract_holds_on_the_firmware() -> None:
    """The contract hal_sim passes, up to the wall contact the catalogue v0 cannot carry."""
    x, y, theta = CONTRACT_START
    rclpy.init(args=arguments(**{
        'can.channel': CHANNEL,
        'start_pose.x': x, 'start_pose.y': y, 'start_pose.theta': theta,
    }))
    rig: Optional[Rig] = None
    probe: Optional[ContractProbe] = None
    try:
        rig = Rig()
        probe = ContractProbe()
        run_motion_contract(probe, {'x': x, 'y': y, 'theta': theta})
    finally:
        if probe is not None:
            probe.destroy_node()
        if rig is not None:
            rig.close()
        rclpy.shutdown()

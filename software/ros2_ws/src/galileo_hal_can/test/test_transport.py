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

"""SocketCAN frames: layout, kernel filters, a real interface, and the simulated bus."""

import os
import socket
import struct
import sys
import time
from typing import List

from galileo_hal_can.transport import (
    datagram_address, DatagramTransport, filters, Frame, open_bus, pack, SocketCanTransport,
    unpack,
)
import pytest


def test_frames_round_trip_through_the_kernel_layout() -> None:
    """Identifier, length, three padding bytes, eight data bytes."""
    frame = Frame(0x211, bytes([1, 2, 3]))
    buffer = pack(frame)
    assert len(buffer) == 16
    assert buffer[4] == 3 and buffer[8:11] == bytes([1, 2, 3])
    assert unpack(buffer) == frame


@pytest.mark.parametrize('flag', [0x80000000, 0x40000000, 0x20000000])
def test_extended_remote_and_error_frames_are_ignored(flag: int) -> None:
    """None of them is a catalogue frame."""
    assert unpack(struct.pack('=IB3x8s', 0x211 | flag, 0, bytes(8))) is None


@pytest.mark.parametrize('frame', [Frame(0x800, b''), Frame(0x10, bytes(9))])
def test_only_classic_frames_are_sent(frame: Frame) -> None:
    """An 11-bit identifier and at most 8 bytes, or nothing leaves."""
    with pytest.raises(ValueError):
        pack(frame)


def test_filters_reject_extended_and_remote_frames() -> None:
    """Each filter also matches the flags, so a 29-bit frame never passes as an 11-bit one."""
    option = filters([(0x210, 0x7F0)])
    identifier, mask = struct.unpack('=II', option)
    assert identifier == 0x210
    assert mask & 0x7F0 == 0x7F0 and mask & 0x80000000 and mask & 0x40000000
    assert not mask & 0x20000000


@pytest.mark.skipif(not os.path.exists('/sys/class/net/vcan0'),
                    reason='needs a vcan0 interface: ip link add dev vcan0 type vcan')
def test_a_virtual_interface_carries_frames_both_ways() -> None:
    """The transport against a kernel vcan interface, where one exists."""
    received: List[Frame] = []
    transport = SocketCanTransport('vcan0', [(0x210, 0x7F0)])
    transport.start(received.append)
    peer = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    peer.bind(('vcan0',))
    try:
        peer.send(pack(Frame(0x110, b'\x01')))
        peer.send(pack(Frame(0x211, b'\x02')))
        transport.send(Frame(0x010, b'\x03'))
        assert unpack(peer.recv(16)) == Frame(0x010, b'\x03')
        deadline = time.monotonic() + 1.0
        while not received and time.monotonic() < deadline:
            time.sleep(0.01)
        assert received == [Frame(0x211, b'\x02')]
    finally:
        peer.close()
        transport.close()


def _bus_name() -> str:
    return f'galileo-test-{os.getpid()}-{time.monotonic_ns()}'


def _board_end(bus: str) -> socket.socket:
    board = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    board.bind(datagram_address(bus, 'board'))
    board.settimeout(1.0)
    return board


@pytest.mark.skipif(not sys.platform.startswith('linux'),
                    reason='the simulated bus lives in the abstract Unix namespace of Linux')
def test_the_simulated_bus_carries_frames_both_ways() -> None:
    """Datagrams of SocketCAN frames, filtered as the kernel would (ADR-054)."""
    bus = _bus_name()
    received: List[Frame] = []
    board = _board_end(bus)
    transport = DatagramTransport(bus, [(0x210, 0x7F0)])
    transport.start(received.append)
    try:
        board.sendto(pack(Frame(0x110, b'\x01')), datagram_address(bus, 'pi'))
        board.sendto(pack(Frame(0x211, b'\x02')), datagram_address(bus, 'pi'))
        board.sendto(b'short', datagram_address(bus, 'pi'))
        transport.send(Frame(0x010, b'\x03'))
        assert unpack(board.recv(16)) == Frame(0x010, b'\x03')
        deadline = time.monotonic() + 1.0
        while not received and time.monotonic() < deadline:
            time.sleep(0.01)
        assert received == [Frame(0x211, b'\x02')]
    finally:
        board.close()
        transport.close()


@pytest.mark.skipif(not sys.platform.startswith('linux'),
                    reason='the simulated bus lives in the abstract Unix namespace of Linux')
def test_a_frame_without_a_board_on_the_bus_is_lost_not_an_error() -> None:
    """As on vcan, nobody listening is not a failure of the bus."""
    transport = DatagramTransport(_bus_name(), [(0x210, 0x7F0)])
    try:
        transport.send(Frame(0x010, b'\x03'))
    finally:
        transport.close()


@pytest.mark.skipif(not sys.platform.startswith('linux'),
                    reason='the simulated bus lives in the abstract Unix namespace of Linux')
def test_a_sim_channel_opens_the_simulated_bus_of_its_board() -> None:
    """Both boards' nodes read can.channel alike: sim:<bus> is Gazebo's (ADR-070)."""
    bus = _bus_name()
    board = _board_end(bus)
    transport = open_bus('sim:' + bus, [(0x220, 0x7F0)])
    try:
        assert isinstance(transport, DatagramTransport)
        transport.send(Frame(0x020, b'\x04'))
        assert unpack(board.recv(16)) == Frame(0x020, b'\x04')
    finally:
        board.close()
        transport.close()

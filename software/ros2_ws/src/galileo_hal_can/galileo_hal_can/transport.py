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
Classic CAN frames on a Linux SocketCAN interface, with the standard library alone.

The Pi only needs raw 11-bit frames: Python's socket module speaks SocketCAN
natively, so the bridge adds no dependency. A transport delivers received
frames on its own thread; everything above it is independent of the bus, which
lets the tests replace it with an in-memory one.
"""

from __future__ import annotations

from dataclasses import dataclass
import select
import socket
import struct
import threading
from typing import Callable, Iterable, Optional, Protocol, Tuple


# struct can_frame: 32-bit identifier, length, three padding bytes, 8 data bytes.
_FRAME = struct.Struct('=IB3x8s')
# struct can_filter: identifier and mask.
_FILTER = struct.Struct('=II')
_STANDARD_MASK = 0x7FF
_EXTENDED, _REMOTE, _ERROR = 0x80000000, 0x40000000, 0x20000000
# Extended (29-bit), remote and error frames are never catalogue frames.
_SPECIAL = _EXTENDED | _REMOTE | _ERROR


@dataclass(frozen=True)
class Frame:
    """One classic CAN frame: an 11-bit identifier and up to 8 data bytes."""

    identifier: int
    data: bytes


Receiver = Callable[[Frame], None]


class Transport(Protocol):
    """A CAN bus seen from the Pi: frames go out, received frames come back on a thread."""

    def start(self, receiver: Receiver) -> None:
        """Start delivering received frames to ``receiver``, on a thread of the transport."""

    def send(self, frame: Frame) -> None:
        """Queue one frame, without blocking; raise OSError if the bus cannot take it."""

    def close(self) -> None:
        """Stop the reception and release the bus."""


def pack(frame: Frame) -> bytes:
    """Return the SocketCAN buffer of ``frame``."""
    if not 0 <= frame.identifier <= _STANDARD_MASK or len(frame.data) > 8:
        raise ValueError(f'not a classic frame: 0x{frame.identifier:X}, {len(frame.data)} bytes')
    return _FRAME.pack(frame.identifier, len(frame.data), frame.data.ljust(8, b'\x00'))


def unpack(buffer: bytes) -> Optional[Frame]:
    """Return the frame of a SocketCAN buffer; None for an extended, remote or error frame."""
    identifier, length, data = _FRAME.unpack(buffer[:_FRAME.size])
    if identifier & _SPECIAL or length > 8:
        return None
    return Frame(identifier & _STANDARD_MASK, data[:length])


def filters(prefixes: Iterable[Tuple[int, int]]) -> bytes:
    """Return a CAN_RAW_FILTER option accepting identifiers that match (value, mask) pairs."""
    # Matching the extended and remote flags keeps 29-bit and remote frames
    # out. Never the error flag: a mask carrying it files the filter among the
    # error-frame filters, and no data frame would ever pass.
    return b''.join(_FILTER.pack(value, mask | _EXTENDED | _REMOTE) for value, mask in prefixes)


class SocketCanTransport:
    """A raw SocketCAN socket on one interface, receiving only what ``accepted`` lets through."""

    def __init__(self, channel: str, accepted: Iterable[Tuple[int, int]]) -> None:
        self._socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        # The kernel drops everything else, so the Pi never reads back its own
        # commands nor frames meant for other boards.
        self._socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters(accepted))
        self._socket.bind((channel,))
        # Sending never blocks the HAL: a full queue raises instead.
        self._socket.setblocking(False)
        self._running = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self, receiver: Receiver) -> None:
        """Start the reception thread."""
        self._running.set()
        self._thread = threading.Thread(target=self._receive, args=(receiver,), daemon=True)
        self._thread.start()

    def send(self, frame: Frame) -> None:
        """Queue one frame on the interface."""
        self._socket.send(pack(frame))

    def close(self) -> None:
        """Stop the reception thread and close the socket."""
        self._running.clear()
        if self._thread is not None:
            self._thread.join(1.0)
        self._socket.close()

    def _receive(self, receiver: Receiver) -> None:
        while self._running.is_set():
            readable, _, _ = select.select([self._socket], [], [], 0.1)
            if not readable:
                continue
            try:
                buffer = self._socket.recv(_FRAME.size)
            except BlockingIOError:
                continue
            frame = unpack(buffer)
            if frame is not None:
                receiver(frame)

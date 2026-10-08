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

"""Python codec of the catalogue: byte layouts, rounding and refusals."""

import math
import struct
from typing import Callable, Dict, List

from galileo_can_catalog import Catalog, CodecError, Message, quantize
import pytest


def _float32(value: float) -> float:
    unpacked: float = struct.unpack('<f', struct.pack('<f', value))[0]
    return unpacked


def test_grant_layout_is_little_endian(catalog: Catalog) -> None:
    """txn, allowed, then the duration in milliseconds, rounded down."""
    grant = catalog.message('drive_grant')
    assert grant.encode({'txn': 3, 'allowed': True, 'duration': 0.1209}) == bytes(
        [0x03, 0x01, 0x78, 0x00])


def test_negative_values_are_twos_complement(catalog: Catalog) -> None:
    """A negative coordinate travels as a little-endian two's complement."""
    goto = catalog.message('motion_goto')
    payload = goto.encode({'txn': 1, 'x': -1.5, 'y': 0.25, 'theta': -math.pi})
    assert payload == bytes([0x01, 0x24, 0xFA, 0xFA, 0x00, 0x48, 0x85])
    decoded = goto.decode(payload)
    assert decoded['x'] == pytest.approx(-1.5)
    assert decoded['theta'] == pytest.approx(-3.1416)


def test_flags_are_bits_in_declaration_order(catalog: Catalog) -> None:
    """Bit i is the i-th name of the list, in one byte or two."""
    heartbeat = catalog.message('motors_heartbeat')
    payload = heartbeat.encode(
        {'boot_id': 0x1234, 'uptime_ms': 70_000, 'status': {'link_open', 'imu_ok'}})
    assert payload == bytes([0x34, 0x12, 0x70, 0x11, 0x01, 0x00, 0x09])
    assert heartbeat.decode(payload)['status'] == frozenset({'link_open', 'imu_ok'})
    health = catalog.message('motors_health')
    payload = health.encode({
        'failures': {'right_motor'}, 'warnings': set(), 'battery': 24.37,
        'imu_temperature': -5.4,
    })
    assert payload == bytes([0x00, 0x08, 0x00, 0x00, 0x85, 0x09, 0xFB])


def test_rounding_never_raises_a_limit_nor_shrinks_a_bound() -> None:
    """Ties go away from zero; down and up survive float32 representation error."""
    assert quantize(0.125, 0.25, 'nearest') == 1
    assert quantize(-0.125, 0.25, 'nearest') == -1
    assert quantize(0.37, 0.25, 'nearest') == 1
    assert quantize(0.4249, 0.05, 'down') == 8
    assert quantize(_float32(0.4), 0.05, 'down') == 8
    assert quantize(0.4001, 0.001, 'up') == 401
    assert quantize(_float32(0.4), 0.001, 'up') == 400
    assert quantize(-0.0004, 0.001, 'nearest') == 0


@pytest.mark.parametrize('value, problem', [
    (math.nan, 'not finite'),
    (math.inf, 'not finite'),
    (40.0, 'outside [-32.768, 32.767] m'),
    (True, 'not a number'),
    ('1.0', 'not a number'),
])
def test_scaled_values_are_checked(catalog: Catalog, value: object, problem: str) -> None:
    """A value that does not fit is refused, never clipped into a valid one."""
    with pytest.raises(CodecError) as error:
        catalog.message('motion_translate').encode({'txn': 1, 'distance': value})
    assert 'motion_translate.distance' in str(error.value)
    assert problem in str(error.value)


@pytest.mark.parametrize('message, field, value, problem', [
    ('drive_grant', 'txn', 0, 'zero is reserved'),
    ('drive_grant', 'txn', 256, 'outside [0, 255]'),
    ('drive_grant', 'txn', 1.0, 'not an integer'),
    ('drive_grant', 'allowed', 1, 'not a bool'),
    ('motion_status', 'state', 'unknown', 'reserved and never sent'),
    ('motion_status', 'state', 'parked', 'is not a motion_state'),
    ('motion_status', 'state', 2, 'is not a motion_state'),
    ('motors_heartbeat', 'status', {'flying'}, 'is not one of link_open'),
    ('motors_heartbeat', 'status', 'link_open', 'not a set of flag names'),
])
def test_values_are_checked(
    catalog: Catalog,
    sample: Callable[[Message, int], Dict[str, object]],
    message: str, field: str, value: object, problem: str,
) -> None:
    """Reserved zeros, unknown labels and wrong types never reach the bus."""
    values = sample(catalog.message(message), 0)
    values[field] = value
    with pytest.raises(CodecError) as error:
        catalog.message(message).encode(values)
    assert problem in str(error.value)


def test_fields_must_all_be_given(catalog: Catalog) -> None:
    """A missing or unexpected field is an error, not a default."""
    rotate = catalog.message('motion_rotate')
    with pytest.raises(CodecError, match='missing'):
        rotate.encode({'txn': 1})
    with pytest.raises(CodecError, match='unexpected'):
        rotate.encode({'txn': 1, 'angle': 0.1, 'speed': 1.0})


@pytest.mark.parametrize('message, payload, problem', [
    ('motion_rotate', bytes([0x01, 0x00]), '2 bytes, expected 3'),
    ('motion_rotate', bytes([0x00, 0x00, 0x00]), 'zero is reserved'),
    ('drive_grant', bytes([0x01, 0x02, 0x00, 0x00]), 'not a bool'),
    ('link_ack', bytes([0x01, 0x00, 0x01, 0x00, 0x00]), 'not a link_verdict'),
    ('link_ack', bytes([0x01, 0x00, 0x01, 0x00, 0x09]), 'not a link_verdict'),
    ('motors_heartbeat', bytes([0x01, 0x00, 0, 0, 0, 0, 0x40]), 'undeclared bits'),
    ('motors_health', bytes([0x00, 0x10, 0, 0, 0, 0, 0]), 'undeclared bits'),
])
def test_malformed_payloads_are_refused(
    catalog: Catalog, message: str, payload: bytes, problem: str,
) -> None:
    """A zeroed or corrupted payload never decodes into a verdict or an identifier."""
    with pytest.raises(CodecError) as error:
        catalog.message(message).decode(payload)
    assert problem in str(error.value)


def test_every_frame_survives_a_round_trip(
    catalog: Catalog, samples: Dict[str, List[Dict[str, object]]],
) -> None:
    """Decoding what was encoded gives back each value, quantized."""
    for name, variants in samples.items():
        message = catalog.message(name)
        for values in variants:
            payload = message.encode(values)
            assert len(payload) == message.size
            decoded = message.decode(payload)
            for field in message.fields:
                sent = values[field.name]
                if field.scale is None:
                    assert decoded[field.name] == sent, (name, field.name)
                    continue
                value = decoded[field.name]
                assert isinstance(sent, float) and isinstance(value, float)
                expected = quantize(sent, field.scale, field.rounding) * field.scale
                assert value == pytest.approx(expected), (name, field.name)
                assert abs(value - sent) <= field.scale, (name, field.name)


def test_frames_are_found_by_identifier(catalog: Catalog) -> None:
    """The bridge decodes a received frame from its identifier alone."""
    payload = catalog.message('motion_translate').encode({'txn': 9, 'distance': -0.2})
    message, values = catalog.decode(0x114, payload)
    assert message.name == 'motion_translate'
    assert values == {'txn': 9, 'distance': pytest.approx(-0.2)}
    with pytest.raises(KeyError):
        catalog.decode(0x7F0, b'')

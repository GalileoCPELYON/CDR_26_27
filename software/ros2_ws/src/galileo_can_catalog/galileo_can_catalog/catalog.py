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
The CAN catalogue: one definition of the wire protocol between the Pi and the boards.

``config/catalog.yaml`` is loaded and checked here, once, for every consumer:
the Pi encodes and decodes frames with :class:`Message`, and the firmware
compiles the C codec that :mod:`galileo_can_catalog.c_codegen` derives from
the same :class:`Catalog` (ADR-048).
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import keyword
import math
import os
import re
from typing import (
    AbstractSet, Any, Dict, FrozenSet, List, Mapping, NoReturn, Optional, Tuple, Union,
)
import zlib

import yaml  # type: ignore[import-untyped]


Value = Union[bool, int, float, str, FrozenSet[str]]

MAX_PAYLOAD = 8
# 0x7F0-0x7FF stay free for the bring-up diagnostic frames of the boards.
DIAGNOSTIC_IDENTIFIERS = 0x7F0
# Node 0 is kept for a future broadcast to every board.
NODE_CODES = range(1, 15)
INDEX_CODES = range(0, 16)
CLASS_CODES = range(0, 8)

INTEGER_TYPES: Mapping[str, Tuple[int, bool]] = {
    'u8': (1, False), 'i8': (1, True),
    'u16': (2, False), 'i16': (2, True),
    'u32': (4, False), 'i32': (4, True),
}
OTHER_TYPES: Mapping[str, int] = {'bool': 1, 'enum': 1, 'flags8': 1, 'flags16': 2}
FLAG_TYPES = ('flags8', 'flags16')
ROUNDINGS = ('nearest', 'down', 'up')
SENDERS = ('pi', 'board')
RESERVED_LABEL = 'unknown'

# A value within this fraction of a quantization step from a step counts as
# on it: far above float32 representation error, far below any physical
# meaning. Without it 0.4 / 0.05 computed in float32 floors to 7, not 8.
QUANTUM_SLACK = 1e-6
QUANTUM_FLOOR = 1e-9

_NAME = re.compile(r'[a-z][a-z0-9_]*\Z')
# Names become C identifiers, and the generated header is also read by C++.
_RESERVED_NAMES = frozenset({
    'alignas', 'alignof', 'and', 'auto', 'bool', 'break', 'case', 'catch', 'char',
    'class', 'const', 'continue', 'default', 'delete', 'do', 'double', 'else',
    'enum', 'explicit', 'extern', 'false', 'float', 'for', 'friend', 'goto', 'if',
    'inline', 'int', 'long', 'mutable', 'namespace', 'new', 'not', 'operator',
    'or', 'private', 'protected', 'public', 'register', 'restrict', 'return',
    'short', 'signed', 'sizeof', 'static', 'struct', 'switch', 'template', 'this',
    'throw', 'true', 'try', 'typedef', 'typename', 'union', 'unsigned', 'using',
    'virtual', 'void', 'volatile', 'while', 'xor',
})


class CatalogError(ValueError):
    """The catalogue file breaks a rule of the wire format."""


class CodecError(ValueError):
    """A value does not fit its field, or a payload does not decode."""


def quantize(value: float, scale: float, rounding: str) -> int:
    """
    Return the integer that carries ``value`` at ``scale``.

    ``down`` never rounds a limit up and ``up`` never rounds an error bound
    down; ``nearest`` breaks ties away from zero. The generated C codec
    computes exactly this, so both sides agree on every frame.
    """
    if not math.isfinite(value):
        raise CodecError(f'{value!r} is not finite')
    exact = value / scale
    slack = abs(exact) * QUANTUM_SLACK + QUANTUM_FLOOR
    if rounding == 'down':
        return math.floor(exact + slack)
    if rounding == 'up':
        return math.ceil(exact - slack)
    return int(math.copysign(math.floor(abs(exact) + 0.5), exact))


def frame_bits(size: int) -> int:
    """Return the worst-case length on the bus of a classic frame of ``size`` data bytes."""
    # 47 framing bits with an 11-bit identifier, and one stuff bit every four
    # bits at worst between start of frame and the end of the CRC.
    return 47 + 8 * size + (34 + 8 * size - 1) // 4


@dataclass(frozen=True)
class PriorityClass:
    """Priority class: the three high bits of the identifier, and who sends it."""

    name: str
    code: int
    sender: str


@dataclass(frozen=True)
class Enumeration:
    """Named values of a one-byte field; zero is reserved and never on the wire."""

    name: str
    values: Mapping[str, int]

    @property
    def labels(self) -> Tuple[str, ...]:
        """Return the labels a frame may carry, without the reserved one."""
        return tuple(label for label in self.values if label != RESERVED_LABEL)

    def code(self, label: object) -> int:
        """Return the code of ``label``; the reserved label is never sent."""
        if not isinstance(label, str) or label not in self.values:
            raise CodecError(f'{label!r} is not a {self.name}')
        if label == RESERVED_LABEL:
            raise CodecError(f'{self.name} {RESERVED_LABEL} is reserved and never sent')
        return self.values[label]

    def label(self, code: int) -> str:
        """Return the label of ``code``; zero and undeclared codes are refused."""
        for label, value in self.values.items():
            if value == code and label != RESERVED_LABEL:
                return label
        raise CodecError(f'{code} is not a {self.name} a frame may carry')


@dataclass(frozen=True)
class Field:
    """One field of a payload: its place, its wire type and its physical meaning."""

    name: str
    kind: str
    offset: int
    size: int
    scale: Optional[float] = None
    unit: str = ''
    rounding: str = 'nearest'
    nonzero: bool = False
    enumeration: Optional[Enumeration] = None
    bits: Tuple[str, ...] = ()
    description: str = ''

    @property
    def signed(self) -> bool:
        """Return whether the wire integer is two's complement."""
        return self.kind in INTEGER_TYPES and INTEGER_TYPES[self.kind][1]

    @property
    def raw_bounds(self) -> Tuple[int, int]:
        """Return the smallest and largest integer the field can carry."""
        width = 8 * self.size
        if self.signed:
            return -(1 << (width - 1)), (1 << (width - 1)) - 1
        return 0, (1 << width) - 1

    def to_raw(self, value: object) -> int:
        """Return the wire integer of ``value``, or raise CodecError."""
        if self.kind == 'bool':
            if not isinstance(value, bool):
                raise CodecError(f'{value!r} is not a bool')
            return int(value)
        if self.kind == 'enum':
            assert self.enumeration is not None
            return self.enumeration.code(value)
        if self.kind in FLAG_TYPES:
            return self._flags_to_raw(value)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise CodecError(f'{value!r} is not a number')
        if self.scale is None:
            if not isinstance(value, int):
                raise CodecError(f'{value!r} is not an integer')
            raw = value
        else:
            raw = quantize(float(value), self.scale, self.rounding)
        low, high = self.raw_bounds
        if not low <= raw <= high:
            raise CodecError(f'{value!r} lies outside {self._range_text()}')
        if self.nonzero and raw == 0:
            raise CodecError('zero is reserved')
        return raw

    def from_raw(self, raw: int) -> Value:
        """Return the value of the wire integer ``raw``, or raise CodecError."""
        if self.kind == 'bool':
            if raw not in (0, 1):
                raise CodecError(f'{raw} is not a bool')
            return raw == 1
        if self.kind == 'enum':
            assert self.enumeration is not None
            return self.enumeration.label(raw)
        if self.kind in FLAG_TYPES:
            if raw >> len(self.bits):
                raise CodecError(f'undeclared bits in 0x{raw:x}')
            return frozenset(name for bit, name in enumerate(self.bits) if raw >> bit & 1)
        if self.nonzero and raw == 0:
            raise CodecError('zero is reserved')
        if self.scale is None:
            return raw
        return raw * self.scale

    def _flags_to_raw(self, value: object) -> int:
        if not isinstance(value, (set, frozenset, list, tuple)):
            raise CodecError(f'{value!r} is not a set of flag names')
        raw = 0
        for name in value:
            if name not in self.bits:
                raise CodecError(f'{name!r} is not one of {", ".join(self.bits)}')
            raw |= 1 << self.bits.index(name)
        return raw

    def _range_text(self) -> str:
        low, high = self.raw_bounds
        if self.scale is None:
            return f'[{low}, {high}]'
        return f'[{low * self.scale:g}, {high * self.scale:g}] {self.unit}'


@dataclass(frozen=True)
class Completion:
    """The earlier frame that a message completes, joined on a shared key field."""

    message: str
    key: str


@dataclass(frozen=True)
class Message:
    """One frame of the catalogue."""

    name: str
    node: str
    priority: PriorityClass
    index: int
    identifier: int
    fields: Tuple[Field, ...]
    period: Optional[float] = None
    completes: Optional[Completion] = None
    description: str = ''

    @property
    def size(self) -> int:
        """Return the payload length in bytes, which is also the frame DLC."""
        return sum(field.size for field in self.fields)

    @property
    def sender(self) -> str:
        """Return who puts this frame on the bus: ``pi`` or ``board``."""
        return self.priority.sender

    def field(self, name: str) -> Field:
        """Return the field called ``name``."""
        for field in self.fields:
            if field.name == name:
                return field
        raise KeyError(f'{self.name} has no field {name!r}')

    def encode(self, values: Mapping[str, object]) -> bytes:
        """Return the payload carrying ``values``, one entry per field."""
        names = [field.name for field in self.fields]
        missing = [name for name in names if name not in values]
        extra = sorted(set(values) - set(names))
        if missing or extra:
            raise CodecError(f'{self.name}: missing {missing}, unexpected {extra}')
        payload = bytearray(self.size)
        for field in self.fields:
            try:
                raw = field.to_raw(values[field.name])
            except CodecError as error:
                raise CodecError(f'{self.name}.{field.name}: {error}') from None
            mask = (1 << (8 * field.size)) - 1
            payload[field.offset:field.offset + field.size] = (raw & mask).to_bytes(
                field.size, 'little')
        return bytes(payload)

    def decode(self, data: bytes) -> Dict[str, Value]:
        """Return the values carried by ``data``, refusing any malformed payload."""
        if len(data) != self.size:
            raise CodecError(f'{self.name}: {len(data)} bytes, expected {self.size}')
        values: Dict[str, Value] = {}
        for field in self.fields:
            raw = int.from_bytes(
                data[field.offset:field.offset + field.size], 'little', signed=field.signed)
            try:
                values[field.name] = field.from_raw(raw)
            except CodecError as error:
                raise CodecError(f'{self.name}.{field.name}: {error}') from None
        return values


@dataclass(frozen=True)
class Catalog:
    """The whole protocol, checked, with the fingerprint both sides exchange."""

    bitrate: int
    classes: Mapping[str, PriorityClass]
    nodes: Mapping[str, int]
    enumerations: Mapping[str, Enumeration]
    messages: Mapping[str, Message]
    by_identifier: Mapping[int, Message]
    fingerprint: int

    def message(self, name: str) -> Message:
        """Return the message called ``name``."""
        return self.messages[name]

    def identify(self, identifier: int) -> Message:
        """Return the message of a CAN identifier; KeyError if none."""
        return self.by_identifier[identifier]

    def decode(self, identifier: int, data: bytes) -> Tuple[Message, Dict[str, Value]]:
        """Return the message of a received frame and the values it carries."""
        message = self.identify(identifier)
        return message, message.decode(data)

    def bus_load(self) -> float:
        """Return the worst-case share of the bus taken by the periodic frames."""
        bits = sum(
            frame_bits(message.size) / message.period
            for message in self.messages.values() if message.period is not None
        )
        return bits / self.bitrate


def installed_catalog_path() -> str:
    """Return the path of the installed catalogue."""
    from ament_index_python.packages import get_package_share_directory

    share = get_package_share_directory('galileo_can_catalog')
    return os.path.join(share, 'config', 'catalog.yaml')


def load_catalog(path: Optional[str] = None) -> Catalog:
    """Load and check a catalogue file, by default the installed one."""
    if path is None:
        path = installed_catalog_path()
    with open(path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    return parse_catalog(document)


def parse_catalog(document: object) -> Catalog:
    """Check a loaded catalogue document and build the catalogue, or raise CatalogError."""
    root = _section(document, 'catalogue', {'bus', 'classes', 'nodes', 'enums', 'messages'})
    bus = _section(root['bus'], 'bus', {'bitrate'})
    bitrate = _integer(bus['bitrate'], 'bus.bitrate', range(10_000, 1_000_001))
    classes = _parse_classes(root['classes'])
    nodes = _parse_nodes(root['nodes'])
    enumerations = {
        name: _parse_enumeration(name, spec) for name, spec in _entries(root['enums'], 'enums')
    }
    messages: Dict[str, Message] = {}
    by_identifier: Dict[int, Message] = {}
    for name, spec in _entries(root['messages'], 'messages'):
        message = _parse_message(name, spec, classes, nodes, enumerations)
        other = by_identifier.get(message.identifier)
        if other is not None:
            _fail(f'messages.{name}',
                  f'identifier 0x{message.identifier:03X} is taken by {other.name}')
        messages[name] = message
        by_identifier[message.identifier] = message
    for message in messages.values():
        _check_completion(message, messages)
    used = {
        field.enumeration.name for message in messages.values() for field in message.fields
        if field.enumeration is not None
    }
    for name in enumerations:
        if name not in used:
            _fail(f'enums.{name}', 'no field uses it')
    return Catalog(
        bitrate=bitrate,
        classes=classes,
        nodes=nodes,
        enumerations=enumerations,
        messages=messages,
        by_identifier=by_identifier,
        fingerprint=_fingerprint(bitrate, messages),
    )


def _parse_classes(document: object) -> Dict[str, PriorityClass]:
    classes: Dict[str, PriorityClass] = {}
    codes: Dict[int, str] = {}
    for name, spec in _entries(document, 'classes'):
        where = f'classes.{name}'
        entry = _section(spec, where, {'code', 'sender'})
        code = _integer(entry['code'], f'{where}.code', CLASS_CODES)
        if code in codes:
            _fail(where, f'code {code} is taken by {codes[code]}')
        sender = entry['sender']
        if sender not in SENDERS:
            _fail(f'{where}.sender', f'{sender!r} is not one of {", ".join(SENDERS)}')
        codes[code] = name
        classes[name] = PriorityClass(name, code, sender)
    return classes


def _parse_nodes(document: object) -> Dict[str, int]:
    nodes: Dict[str, int] = {}
    for name, code in _entries(document, 'nodes'):
        value = _integer(code, f'nodes.{name}', NODE_CODES)
        if value in nodes.values():
            _fail(f'nodes.{name}', f'code {value} is already taken')
        nodes[name] = value
    return nodes


def _parse_enumeration(name: str, document: object) -> Enumeration:
    where = f'enums.{name}'
    values: Dict[str, int] = {}
    for label, code in _entries(document, where):
        value = _integer(code, f'{where}.{label}', range(0, 256))
        if value in values.values():
            _fail(f'{where}.{label}', f'code {value} is already taken')
        values[label] = value
    if values.get(RESERVED_LABEL) != 0:
        _fail(where, f'zero must be reserved as {RESERVED_LABEL}: 0')
    if len(values) < 2:
        _fail(where, 'declares no value a frame may carry')
    return Enumeration(name, values)


def _parse_message(
    name: str,
    document: object,
    classes: Mapping[str, PriorityClass],
    nodes: Mapping[str, int],
    enumerations: Mapping[str, Enumeration],
) -> Message:
    where = f'messages.{name}'
    spec = _section(
        document, where, {'node', 'class', 'index', 'fields'},
        {'period', 'completes', 'description'},
    )
    node = spec['node']
    if node not in nodes:
        _fail(f'{where}.node', f'{node!r} is not a declared node')
    priority = spec['class']
    if priority not in classes:
        _fail(f'{where}.class', f'{priority!r} is not a declared class')
    index = _integer(spec['index'], f'{where}.index', INDEX_CODES)
    identifier = classes[priority].code << 8 | nodes[node] << 4 | index
    if identifier >= DIAGNOSTIC_IDENTIFIERS:
        _fail(where, f'identifier 0x{identifier:03X} is kept for bring-up diagnostics')
    period = None
    if 'period' in spec:
        period = _number(spec['period'], f'{where}.period')
    completes = None
    if 'completes' in spec:
        join = _section(spec['completes'], f'{where}.completes', {'message', 'key'})
        completes = Completion(str(join['message']), str(join['key']))
    fields = _parse_fields(where, spec['fields'], enumerations)
    size = sum(field.size for field in fields)
    if size > MAX_PAYLOAD:
        _fail(where, f'{size} bytes do not fit a classic frame of {MAX_PAYLOAD}')
    return Message(
        name=name,
        node=node,
        priority=classes[priority],
        index=index,
        identifier=identifier,
        fields=fields,
        period=period,
        completes=completes,
        description=_text(spec.get('description', ''), f'{where}.description'),
    )


def _parse_fields(
    where: str, document: object, enumerations: Mapping[str, Enumeration],
) -> Tuple[Field, ...]:
    if not isinstance(document, list) or not document:
        _fail(f'{where}.fields', 'must be a non-empty list')
    fields: List[Field] = []
    offset = 0
    for position, entry in enumerate(document):
        field = _parse_field(f'{where}.fields[{position}]', entry, offset, enumerations)
        if any(other.name == field.name for other in fields):
            _fail(f'{where}.fields', f'{field.name!r} appears twice')
        fields.append(field)
        offset += field.size
    return tuple(fields)


def _parse_field(
    where: str, document: object, offset: int, enumerations: Mapping[str, Enumeration],
) -> Field:
    spec = _section(
        document, where, {'name', 'type'},
        {'scale', 'unit', 'round', 'nonzero', 'enum', 'bits', 'description'},
    )
    name = _name(spec['name'], f'{where}.name')
    where = f'{where} ({name})'
    kind = spec['type']
    if kind not in INTEGER_TYPES and kind not in OTHER_TYPES:
        known = ', '.join([*INTEGER_TYPES, *OTHER_TYPES])
        _fail(where, f'type {kind!r} is not one of {known}')
    size = INTEGER_TYPES[kind][0] if kind in INTEGER_TYPES else OTHER_TYPES[kind]
    integer = kind in INTEGER_TYPES
    for key, allowed in (
        ('scale', integer), ('unit', 'scale' in spec), ('round', 'scale' in spec),
        ('nonzero', integer and 'scale' not in spec), ('enum', kind == 'enum'),
        ('bits', kind in FLAG_TYPES),
    ):
        if key in spec and not allowed:
            _fail(where, f'{key!r} does not apply to this field')
    if 'scale' in spec and 'unit' not in spec:
        _fail(where, 'a scaled field needs its unit')
    scale = None
    if 'scale' in spec:
        scale = _number(spec['scale'], f'{where}.scale')
    rounding = spec.get('round', 'nearest')
    if rounding not in ROUNDINGS:
        _fail(f'{where}.round', f'{rounding!r} is not one of {", ".join(ROUNDINGS)}')
    nonzero = spec.get('nonzero', False)
    if not isinstance(nonzero, bool):
        _fail(f'{where}.nonzero', 'must be true or false')
    enumeration = None
    if kind == 'enum':
        reference = spec.get('enum')
        if not isinstance(reference, str) or reference not in enumerations:
            _fail(where, f'enum {reference!r} is not declared')
        enumeration = enumerations[reference]
    bits: Tuple[str, ...] = ()
    if kind in FLAG_TYPES:
        names = spec.get('bits')
        if not isinstance(names, list) or not names:
            _fail(f'{where}.bits', 'must be a non-empty list')
        bits = tuple(_name(bit, f'{where}.bits') for bit in names)
        if len(set(bits)) != len(bits):
            _fail(f'{where}.bits', 'a bit appears twice')
        if len(bits) > 8 * size:
            _fail(f'{where}.bits', f'{len(bits)} bits do not fit {kind}')
    return Field(
        name=name,
        kind=kind,
        offset=offset,
        size=size,
        scale=scale,
        unit=_text(spec.get('unit', ''), f'{where}.unit'),
        rounding=rounding,
        nonzero=nonzero,
        enumeration=enumeration,
        bits=bits,
        description=_text(spec.get('description', ''), f'{where}.description'),
    )


def _check_completion(message: Message, messages: Mapping[str, Message]) -> None:
    if message.completes is None:
        return
    where = f'messages.{message.name}.completes'
    prelude = messages.get(message.completes.message)
    if prelude is None or prelude is message:
        _fail(where, f'{message.completes.message!r} is not another message')
    if prelude.node != message.node or prelude.sender != message.sender:
        _fail(where, f'{prelude.name} goes to another node or comes from another sender')
    if prelude.identifier >= message.identifier:
        # Sent first, it must also win arbitration if both wait together.
        _fail(where, f'{prelude.name} must have the lower identifier')
    key = message.completes.key
    try:
        mine, theirs = message.field(key), prelude.field(key)
    except KeyError as error:
        _fail(where, str(error))
    if (mine.kind, mine.scale, mine.nonzero) != (theirs.kind, theirs.scale, theirs.nonzero):
        _fail(where, f'{key} differs between {message.name} and {prelude.name}')


def _fingerprint(bitrate: int, messages: Mapping[str, Message]) -> int:
    # Everything that changes what a frame means, nothing that only documents
    # it: editing a description must not stop the robot from driving.
    wire = {
        'bitrate': bitrate,
        'messages': [
            {
                'identifier': message.identifier,
                'name': message.name,
                'completes': None if message.completes is None else [
                    message.completes.message, message.completes.key],
                'fields': [
                    {
                        'name': field.name,
                        'type': field.kind,
                        'scale': field.scale,
                        'round': field.rounding if field.scale is not None else None,
                        'nonzero': field.nonzero,
                        'enum': None if field.enumeration is None else sorted(
                            field.enumeration.values.items(), key=lambda item: item[1]),
                        'bits': list(field.bits),
                    }
                    for field in message.fields
                ],
            }
            for message in sorted(messages.values(), key=lambda message: message.identifier)
        ],
    }
    text = json.dumps(wire, sort_keys=True, separators=(',', ':'))
    return zlib.crc32(text.encode('utf-8'))


def _fail(where: str, problem: str) -> NoReturn:
    raise CatalogError(f'{where}: {problem}')


def _section(
    document: object, where: str, required: AbstractSet[str],
    optional: AbstractSet[str] = frozenset(),
) -> Dict[str, Any]:
    if not isinstance(document, dict):
        _fail(where, 'must be a mapping')
    missing = sorted(required - document.keys())
    unknown = sorted(document.keys() - required - optional)
    if missing:
        _fail(where, f'missing {", ".join(missing)}')
    if unknown:
        _fail(where, f'unknown {", ".join(map(str, unknown))}')
    return document


def _entries(document: object, where: str) -> List[Tuple[str, Any]]:
    if not isinstance(document, dict) or not document:
        _fail(where, 'must be a non-empty mapping')
    return [(_name(name, f'{where}.{name}'), value) for name, value in document.items()]


def _name(value: object, where: str) -> str:
    if not isinstance(value, str) or not _NAME.match(value):
        _fail(where, f'{value!r} is not a lower_snake_case name')
    if value in _RESERVED_NAMES or keyword.iskeyword(value):
        _fail(where, f'{value!r} is a C, C++ or Python keyword')
    return value


def _integer(value: object, where: str, allowed: range) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value not in allowed:
        _fail(where, f'{value!r} is not an integer in [{allowed.start}, {allowed.stop - 1}]')
    return value


def _number(value: object, where: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        _fail(where, f'{value!r} is not a number')
    if not math.isfinite(value) or value <= 0.0:
        _fail(where, f'{value!r} is not finite and positive')
    return float(value)


def _text(value: object, where: str) -> str:
    if not isinstance(value, str):
        _fail(where, 'must be text')
    return value.strip()

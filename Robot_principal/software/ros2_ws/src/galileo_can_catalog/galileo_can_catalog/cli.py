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
Command line of the catalogue: list it, decode a bus capture, generate the C codec.

``decode`` reads candump output on stdin, so a board can be watched with a
USB-CAN adapter before the Pi bridge exists::

    candump can0 | ros2 run galileo_can_catalog can_catalog decode
"""

from __future__ import annotations

import argparse
import re
import sys
from typing import List, Optional, Sequence

from galileo_can_catalog.c_codegen import write_c
from galileo_can_catalog.catalog import (
    Catalog,
    CatalogError,
    CodecError,
    Field,
    load_catalog,
    Message,
    Value,
)


# "  can0  110   [6]  01 00 2A ..." (candump) or "can0 110#01002A..." (candump -L, cansend).
_DUMP = re.compile(r'\b([0-9A-Fa-f]{3})\s+\[(\d)\]((?:\s+[0-9A-Fa-f]{2})*)\s*$')
_LOG = re.compile(r'\b([0-9A-Fa-f]{3})#([0-9A-Fa-f]*)\s*$')


def describe_field(field: Field) -> str:
    """Return one field as ``name:type``, with its scale, unit and rounding."""
    text = f'{field.name}:{field.kind}'
    if field.enumeration is not None:
        text += f'<{field.enumeration.name}>'
    if field.scale is not None:
        text += f'*{field.scale:g}{field.unit}'
        if field.rounding != 'nearest':
            text += f'({field.rounding})'
    if field.nonzero:
        text += '!'
    return text


def describe(catalog: Catalog) -> str:
    """Return the catalogue as a table, one line per frame, by identifier."""
    lines = [
        f'fingerprint 0x{catalog.fingerprint:08X}, {catalog.bitrate} bit/s, '
        f'periodic load {catalog.bus_load():.1%}',
    ]
    for identifier in sorted(catalog.by_identifier):
        message = catalog.by_identifier[identifier]
        route = f'pi -> {message.node}' if message.sender == 'pi' else f'{message.node} -> pi'
        rate = f'{message.period * 1000:g} ms' if message.period is not None else 'event'
        fields = ', '.join(describe_field(field) for field in message.fields)
        lines.append(
            f'0x{identifier:03X}  {message.name:<18} {route:<12} {message.size} B  '
            f'{rate:<7} {fields}')
    return '\n'.join(lines)


def format_value(value: Value) -> str:
    """Return a decoded value as the capture shows it."""
    if isinstance(value, bool):
        return str(value).lower()
    if isinstance(value, frozenset):
        return '{' + ','.join(sorted(value)) + '}'
    if isinstance(value, float):
        return f'{value:g}'
    return str(value)


def decode_line(catalog: Catalog, line: str) -> Optional[str]:
    """Return a candump line decoded against the catalogue, or None if it holds no frame."""
    found = _DUMP.search(line)
    if found is not None:
        identifier, data = int(found.group(1), 16), bytes.fromhex(found.group(3))
        if len(data) != int(found.group(2)):
            return None
    else:
        found = _LOG.search(line)
        if found is None or len(found.group(2)) % 2:
            return None
        identifier, data = int(found.group(1), 16), bytes.fromhex(found.group(2))
    try:
        message: Message = catalog.identify(identifier)
    except KeyError:
        return f'0x{identifier:03X} (not in the catalogue) {data.hex(" ").upper()}'
    try:
        values = message.decode(data)
    except CodecError as error:
        return f'0x{identifier:03X} {message.name} INVALID: {error}'
    text = ' '.join(f'{name}={format_value(value)}' for name, value in values.items())
    return f'0x{identifier:03X} {message.name} {text}'


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the command line; return the exit status."""
    parser = argparse.ArgumentParser(
        prog='can_catalog', description='CAN catalogue of the robot (ADR-048).')
    parser.add_argument('--catalog', help='catalog.yaml to read instead of the installed one')
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('list', help='print every frame, by identifier')
    commands.add_parser('decode', help='decode candump output read on stdin')
    generate = commands.add_parser('generate-c', help='write the C codec of the firmware')
    generate.add_argument('directory')
    args = parser.parse_args(argv)
    try:
        catalog = load_catalog(args.catalog)
    except (CatalogError, OSError) as error:
        print(f'can_catalog: {error}', file=sys.stderr)
        return 1
    if args.command == 'list':
        print(describe(catalog))
    elif args.command == 'decode':
        for line in sys.stdin:
            decoded = decode_line(catalog, line)
            if decoded is not None:
                print(decoded, flush=True)
    else:
        written: List[str] = list(write_c(catalog, args.directory))
        print('\n'.join(written))
    return 0


if __name__ == '__main__':
    sys.exit(main())

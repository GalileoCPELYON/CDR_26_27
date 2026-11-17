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
The C codec of the catalogue, for the firmware of the boards.

The firmware build calls this generator, the way it turns robot.yaml into
robot_params.h: the header and the source are never written by hand, never
committed, and quantize exactly as :func:`galileo_can_catalog.quantize`.
The output compiles warning-free under the firmware's flags (C11,
-Wconversion -Wdouble-promotion) and the header is readable from C++.
"""

from __future__ import annotations

import os
import textwrap
from typing import List, Tuple

from galileo_can_catalog.catalog import (
    Catalog,
    Enumeration,
    Field,
    FLAG_TYPES,
    Message,
    QUANTUM_FLOOR,
    QUANTUM_SLACK,
    RESERVED_LABEL,
)


HEADER_NAME = 'can_catalog.h'
SOURCE_NAME = 'can_catalog.c'
PREFIX = 'cc'

_C_INTEGERS = {
    'u8': 'uint8_t', 'i8': 'int8_t', 'u16': 'uint16_t',
    'i16': 'int16_t', 'u32': 'uint32_t', 'i32': 'int32_t',
}
_ROUNDING = {'nearest': 'CC_ROUND_NEAREST', 'down': 'CC_ROUND_DOWN', 'up': 'CC_ROUND_UP'}


def type_name(name: str) -> str:
    """Return the C type name of a catalogue entity."""
    return f'{PREFIX}_{name}_t'


def macro(*parts: str) -> str:
    """Return the C macro name of a catalogue entity."""
    return '_'.join([PREFIX, *parts]).upper()


def member_type(message: Message, field: Field) -> str:
    """Return the C type that holds ``field`` in the struct of ``message``."""
    if field.scale is not None:
        return 'float'
    if field.kind in _C_INTEGERS:
        return _C_INTEGERS[field.kind]
    if field.kind == 'bool':
        return 'bool'
    if field.kind == 'enum':
        assert field.enumeration is not None
        return type_name(field.enumeration.name)
    return type_name(f'{message.name}_{field.name}')


def generate_c(catalog: Catalog) -> Tuple[str, str]:
    """Return the text of the header and of the source."""
    return _header(catalog), _source(catalog)


def write_c(catalog: Catalog, directory: str) -> Tuple[str, str]:
    """Write the header and the source into ``directory``; return their paths."""
    os.makedirs(directory, exist_ok=True)
    header, source = generate_c(catalog)
    paths = os.path.join(directory, HEADER_NAME), os.path.join(directory, SOURCE_NAME)
    for path, text in zip(paths, (header, source)):
        # Rewrite only on change, so the build does not recompile for nothing.
        try:
            with open(path, encoding='utf-8') as stream:
                if stream.read() == text:
                    continue
        except FileNotFoundError:
            pass
        with open(path, 'w', encoding='utf-8') as stream:
            stream.write(text)
    return paths


def _comment(text: str, indent: str = '') -> List[str]:
    lines = textwrap.wrap(text, width=93 - len(indent))
    if not lines:
        return []
    if len(lines) == 1:
        return [f'{indent}/* {lines[0]} */']
    return [f'{indent}/*', *(f'{indent} * {line}' for line in lines), f'{indent} */']


def _field_note(field: Field) -> str:
    notes = []
    if field.scale is not None:
        notes.append(f'{field.unit}, {field.scale:g} per bit')
        if field.rounding != 'nearest':
            notes.append(f'rounded {field.rounding}')
    if field.nonzero:
        notes.append('nonzero')
    note = ', '.join(notes)
    if field.description:
        note = f'{note}. {field.description}' if note else field.description
    return note


def _header(catalog: Catalog) -> str:
    lines = [
        '/*',
        ' * CAN catalogue codec, generated from catalog.yaml by galileo_can_catalog.',
        ' * Do not edit: change the catalogue, the build regenerates this file (ADR-048).',
        ' *',
        ' * Each encode function writes exactly <MESSAGE>_SIZE bytes, little-endian, and',
        ' * returns false, data then undefined, when a value does not fit its field: not',
        ' * finite, out of range, zero where zero is reserved, an undeclared enumeration',
        ' * value. Each decode function returns false, msg then undefined, for a payload',
        ' * of another length or carrying such a value.',
        ' */',
        '#ifndef CAN_CATALOG_H',
        '#define CAN_CATALOG_H',
        '',
        '#include <stdbool.h>',
        '#include <stdint.h>',
        '',
        '/* Exchanged when the link opens: two builds of different catalogues never drive. */',
        f'#define {macro("fingerprint")} 0x{catalog.fingerprint:08X}u',
        f'#define {macro("bitrate")} {catalog.bitrate}u',
        '',
        '/* Identifier = class << 8 | node << 4 | index. */',
        f'#define {macro("class_of")}(id) (((id) >> 8) & 0x7u)',
        f'#define {macro("node_of")}(id) (((id) >> 4) & 0xFu)',
    ]
    for priority in catalog.classes.values():
        lines.append(f'#define {macro("class", priority.name)} {priority.code}u')
    for node, code in catalog.nodes.items():
        lines.append(f'#define {macro("node", node)} {code}u')
    for enumeration in catalog.enumerations.values():
        lines += ['', 'typedef enum {']
        for label, code in enumeration.values.items():
            note = ' /* reserved: never sent, refused on receipt */' * (label == RESERVED_LABEL)
            lines.append(f'    {macro(enumeration.name, label)} = {code},{note}')
        lines.append(f'}} {type_name(enumeration.name)};')
    for message in catalog.messages.values():
        lines += ['', *_message_declarations(message)]
    lines += ['', '#endif', '']
    return '\n'.join(lines)


def _message_declarations(message: Message) -> List[str]:
    name = message.name
    target = f'{message.sender} -> {message.node}' if message.sender == 'pi' else (
        f'{message.node} -> pi')
    rate = f', every {message.period * 1000:g} ms' if message.period is not None else ''
    lines = _comment(f'{name} ({target}{rate}): {message.description}')
    for field in message.fields:
        if field.kind in FLAG_TYPES:
            lines.append('typedef struct {')
            lines += [f'    bool {bit};' for bit in field.bits]
            lines.append(f'}} {type_name(f"{name}_{field.name}")};')
    lines += [
        f'#define {macro(name, "id")} 0x{message.identifier:03X}u',
        f'#define {macro(name, "size")} {message.size}u',
    ]
    for field in message.fields:
        if field.scale is not None:
            # The physical range the field carries, for a sender that saturates.
            low, high = field.raw_bounds
            lines += [
                f'#define {macro(name, field.name, "min")} {_float_literal(low * field.scale)}',
                f'#define {macro(name, field.name, "max")} {_float_literal(high * field.scale)}',
            ]
    lines.append('typedef struct {')
    for field in message.fields:
        note = _field_note(field)
        member = f'    {member_type(message, field)} {field.name};'
        if note and len(member) + len(note) + 6 > 100:
            lines += _comment(note, '    ')
            lines.append(member)
        else:
            lines.append(f'{member} /* {note} */' if note else member)
    lines += [
        f'}} {type_name(name)};',
        f'bool {PREFIX}_{name}_encode(const {type_name(name)} *msg, uint8_t *data);',
        f'bool {PREFIX}_{name}_decode(const uint8_t *data, uint8_t len, {type_name(name)} *msg);',
    ]
    return lines


def _float_literal(value: float) -> str:
    """Return a C float literal; the quantizer's slack absorbs its rounding."""
    text = f'{value:.9g}'
    if not any(mark in text for mark in '.e'):
        text += '.0'
    return f'{text}f'


def _source(catalog: Catalog) -> str:
    fields = [field for message in catalog.messages.values() for field in message.fields]
    scaled = any(field.scale is not None for field in fields)
    signed = any(field.signed for field in fields)
    lines = [
        '/* Generated from catalog.yaml by galileo_can_catalog. Do not edit. */',
        f'#include "{HEADER_NAME}"',
        '',
    ]
    if scaled:
        lines += [
            '#include <math.h>',
            '',
            'typedef enum { CC_ROUND_NEAREST, CC_ROUND_DOWN, CC_ROUND_UP } cc_round_t;',
            '',
            '/* Same arithmetic as galileo_can_catalog.quantize(), in double precision. */',
            'static bool cc_quantize(float value, double scale, cc_round_t mode, double low,',
            '                        double high, int64_t *raw)',
            '{',
            '    const double exact = (double)value / scale;',
            '    /* Not finite: exact - exact is NaN. isfinite() is not used because newlib',
            '     * implements it with a float to double promotion. */',
            '    if (!(exact - exact == 0.0)) {',
            '        return false;',
            '    }',
            f'    const double slack = fabs(exact) * {QUANTUM_SLACK!r} + {QUANTUM_FLOOR!r};',
            '    double q;',
            '    switch (mode) {',
            '    case CC_ROUND_DOWN:',
            '        q = floor(exact + slack);',
            '        break;',
            '    case CC_ROUND_UP:',
            '        q = ceil(exact - slack);',
            '        break;',
            '    default:',
            '        q = exact < 0.0 ? -floor(-exact + 0.5) : floor(exact + 0.5);',
            '        break;',
            '    }',
            '    if (q < low || q > high) {',
            '        return false;',
            '    }',
            '    *raw = (int64_t)q;',
            '    return true;',
            '}',
            '',
        ]
    lines += [
        'static void cc_put(uint8_t *data, uint32_t raw, unsigned size)',
        '{',
        '    for (unsigned i = 0u; i < size; i++) {',
        '        data[i] = (uint8_t)(raw >> (8u * i));',
        '    }',
        '}',
        '',
        'static uint32_t cc_get(const uint8_t *data, unsigned size)',
        '{',
        '    uint32_t raw = 0u;',
        '    for (unsigned i = 0u; i < size; i++) {',
        '        raw |= (uint32_t)data[i] << (8u * i);',
        '    }',
        '    return raw;',
        '}',
        '',
    ]
    if signed:
        lines += [
            "/* Two's complement of the low size bytes. */",
            'static int32_t cc_signed(uint32_t raw, unsigned size)',
            '{',
            '    if (size == 1u) {',
            '        return (int32_t)(int8_t)(uint8_t)raw;',
            '    }',
            '    if (size == 2u) {',
            '        return (int32_t)(int16_t)(uint16_t)raw;',
            '    }',
            '    return (int32_t)raw;',
            '}',
            '',
        ]
    for enumeration in catalog.enumerations.values():
        lines += _enum_check(enumeration)
    for message in catalog.messages.values():
        lines += _encoder(message) + _decoder(message)
    return '\n'.join(lines)


def _enum_check(enumeration: Enumeration) -> List[str]:
    lines = [f'static bool cc_{enumeration.name}_valid(uint32_t raw)', '{', '    switch (raw) {']
    lines += [f'    case {enumeration.values[label]}u:' for label in enumeration.labels]
    lines += ['        return true;', '    default:', '        return false;', '    }', '}', '']
    return lines


def _bounds(field: Field) -> Tuple[str, str]:
    low, high = field.raw_bounds
    return repr(float(low)), repr(float(high))


def _encoder(message: Message) -> List[str]:
    lines = [f'bool {PREFIX}_{message.name}_encode(const {type_name(message.name)} *msg, '
             'uint8_t *data)', '{']
    if any(field.scale is not None for field in message.fields):
        lines.append('    int64_t raw;')
    for field in message.fields:
        value = f'msg->{field.name}'
        place = f'&data[{field.offset}]'
        size = f'{field.size}u'
        if field.scale is not None:
            low, high = _bounds(field)
            lines += [
                f'    if (!cc_quantize({value}, {field.scale!r}, {_ROUNDING[field.rounding]}, '
                f'{low}, {high}, &raw)) {{',
                '        return false;',
                '    }',
            ]
            wire = '(uint32_t)(int32_t)raw' if field.signed else '(uint32_t)raw'
        elif field.kind == 'bool':
            wire = f'{value} ? 1u : 0u'
        elif field.kind == 'enum':
            assert field.enumeration is not None
            lines += [
                f'    if (!cc_{field.enumeration.name}_valid((uint32_t){value})) {{',
                '        return false;',
                '    }',
            ]
            wire = f'(uint32_t){value}'
        elif field.kind in FLAG_TYPES:
            bits = f'{field.name}_bits'
            lines.append(f'    uint32_t {bits} = 0u;')
            for position, bit in enumerate(field.bits):
                lines += [
                    f'    if ({value}.{bit}) {{',
                    f'        {bits} |= 0x{1 << position:X}u;',
                    '    }',
                ]
            wire = bits
        else:
            if field.nonzero:
                lines += [f'    if ({value} == 0) {{', '        return false;', '    }']
            wire = f'(uint32_t)(int32_t){value}' if field.signed else f'(uint32_t){value}'
        lines.append(f'    cc_put({place}, {wire}, {size});')
    lines += ['    return true;', '}', '']
    return lines


def _decoder(message: Message) -> List[str]:
    name = message.name
    lines = [
        f'bool {PREFIX}_{name}_decode(const uint8_t *data, uint8_t len, '
        f'{type_name(name)} *msg)',
        '{',
        '    uint32_t raw;',
        f'    if (len != {macro(name, "size")}) {{',
        '        return false;',
        '    }',
    ]
    for field in message.fields:
        target = f'msg->{field.name}'
        lines.append(f'    raw = cc_get(&data[{field.offset}], {field.size}u);')
        number = f'cc_signed(raw, {field.size}u)' if field.signed else 'raw'
        if field.nonzero:
            lines += ['    if (raw == 0u) {', '        return false;', '    }']
        if field.scale is not None:
            lines.append(f'    {target} = (float)((double){number} * {field.scale!r});')
        elif field.kind == 'bool':
            lines += [
                '    if (raw > 1u) {',
                '        return false;',
                '    }',
                f'    {target} = raw == 1u;',
            ]
        elif field.kind == 'enum':
            assert field.enumeration is not None
            lines += [
                f'    if (!cc_{field.enumeration.name}_valid(raw)) {{',
                '        return false;',
                '    }',
                f'    {target} = ({member_type(message, field)})raw;',
            ]
        elif field.kind in FLAG_TYPES:
            mask = (1 << len(field.bits)) - 1
            lines += [
                f'    if ((raw & ~0x{mask:X}u) != 0u) {{',
                '        return false;',
                '    }',
            ]
            lines += [
                f'    {target}.{bit} = (raw & 0x{1 << position:X}u) != 0u;'
                for position, bit in enumerate(field.bits)
            ]
        else:
            lines.append(f'    {target} = ({_C_INTEGERS[field.kind]}){number};')
    lines += ['    return true;', '}', '']
    return lines

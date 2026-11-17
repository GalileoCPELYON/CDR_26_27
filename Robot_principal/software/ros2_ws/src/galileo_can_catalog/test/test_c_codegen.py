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
The generated C codec, compiled under the firmware's flags and checked against Python.

The firmware's host tests do not run in this CI; this test does, with the C
compiler every ROS build already has, so a generator change that breaks the
firmware codec or makes it disagree with the Pi fails here first.
"""

import math
from pathlib import Path
import shutil
import subprocess
from typing import Dict, List, Tuple

from galileo_can_catalog import Catalog, Field, Message
from galileo_can_catalog.c_codegen import (
    generate_c,
    HEADER_NAME,
    macro,
    member_type,
    PREFIX,
    SOURCE_NAME,
    type_name,
    write_c,
)
import pytest


# The flags of software/firmware/motors_g473/CMakeLists.txt (MOTORS_WARNINGS).
FIRMWARE_FLAGS = [
    '-std=c11', '-Wall', '-Wextra', '-Wshadow', '-Wdouble-promotion', '-Wformat=2', '-Wundef',
    '-Wconversion', '-Wno-sign-conversion', '-Werror',
]


def _compiler(name: str) -> str:
    path = shutil.which(name)
    assert path is not None, f'{name} is required: it is part of every ROS build toolchain'
    return path


def _run(command: List[str]) -> str:
    result = subprocess.run(command, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    return result.stdout


def _literal(message: Message, field: Field, value: object) -> List[str]:
    """Return C statements assigning ``value`` to ``msg.<field>``."""
    target = f'msg.{field.name}'
    if field.bits:
        assert isinstance(value, frozenset)
        return [f'{target}.{bit} = {"true" if bit in value else "false"};' for bit in field.bits]
    if field.enumeration is not None:
        assert isinstance(value, str)
        return [f'{target} = {macro(field.enumeration.name, value)};']
    if field.kind == 'bool':
        return [f'{target} = {"true" if value else "false"};']
    if field.scale is not None:
        assert isinstance(value, float)
        return [f'{target} = {value!r}f;']
    return [f'{target} = {value};']


def _printed(field: Field) -> Tuple[str, str]:
    """Return the printf conversion and argument that show a decoded field."""
    target = f'msg.{field.name}'
    if field.bits:
        bits = ' | '.join(
            f'({target}.{bit} ? 0x{1 << i:X}u : 0u)' for i, bit in enumerate(field.bits))
        return '%u', f'(unsigned)({bits})'
    if field.scale is not None:
        return '%.9g', f'(double){target}'
    if field.kind == 'bool':
        return '%d', f'{target} ? 1 : 0'
    return '%lld', f'(long long){target}'


def _bytes(payload: bytes) -> str:
    return '{' + ', '.join(f'0x{byte:02X}' for byte in payload) + '}'


def _harness(catalog: Catalog, samples: Dict[str, List[Dict[str, object]]]) -> str:
    """Return a C program printing what the C codec makes of the Python samples."""
    lines = [
        '#include <math.h>',
        '#include <stdio.h>',
        '#include <string.h>',
        f'#include "{HEADER_NAME}"',
        '',
        'static void dump(const char *tag, const uint8_t *data, unsigned size)',
        '{',
        '    printf("%s", tag);',
        '    for (unsigned i = 0u; i < size; i++) {',
        '        printf(" %02X", data[i]);',
        '    }',
        '    printf("\\n");',
        '}',
        '',
        'int main(void)',
        '{',
    ]
    for name, variants in samples.items():
        message = catalog.message(name)
        size = macro(name, 'size')
        encode, decode = f'cc_{name}_encode', f'cc_{name}_decode'
        for variant, values in enumerate(variants):
            tag = f'{name}#{variant}'
            payload = message.encode(values)
            lines += [
                '    {', f'        {type_name(name)} msg;', '        memset(&msg, 0, sizeof msg);',
            ]
            for field in message.fields:
                assignment = _literal(message, field, values[field.name])
                lines += [f'        {line}' for line in assignment]
            lines += [
                f'        uint8_t data[{size}];',
                f'        if ({encode}(&msg, data)) {{',
                f'            dump("encode {tag}", data, {size});',
                '        } else {',
                f'            printf("encode {tag} refused\\n");',
                '        }',
                '    }',
                '    {',
                f'        static const uint8_t wire[] = {_bytes(payload)};',
                f'        {type_name(name)} msg;',
                f'        if ({decode}(wire, (uint8_t)sizeof wire, &msg)) {{',
            ]
            formats, arguments = zip(*(_printed(field) for field in message.fields))
            lines += [
                f'            printf("decode {tag} {" ".join(formats)}\\n", '
                f'{", ".join(arguments)});',
                '        } else {',
                f'            printf("decode {tag} refused\\n");',
                '        }',
                '    }',
            ]
        lines += _refusals(message, variants[0])
        lines += _limits(message, variants[0])
    lines += ['    return 0;', '}', '']
    return '\n'.join(lines)


def _limits(message: Message, values: Dict[str, object]) -> List[str]:
    """Return C blocks printing what the codec makes of each scaled field at its MIN and MAX."""
    name = message.name
    lines = []
    for field in message.fields:
        if field.scale is None:
            continue
        for end in ('min', 'max'):
            lines += [
                '    {', f'        {type_name(name)} msg;', '        memset(&msg, 0, sizeof msg);',
            ]
            for other in message.fields:
                assignment = _literal(message, other, values[other.name])
                lines += [f'        {line}' for line in assignment]
            lines += [
                f'        msg.{field.name} = {macro(name, field.name, end)};',
                f'        uint8_t data[{macro(name, "size")}];',
                f'        if ({PREFIX}_{name}_encode(&msg, data)) {{',
                f'            dump("limit {name}.{field.name}.{end}", &data[{field.offset}], '
                f'{field.size}u);',
                '        } else {',
                f'            printf("limit {name}.{field.name}.{end} refused\\n");',
                '        }',
                '    }',
            ]
    return lines


def _refusals(message: Message, values: Dict[str, object]) -> List[str]:
    """Return C blocks printing 'refused <case> 1' when the C codec refuses a bad frame."""
    name, payload = message.name, message.encode(values)
    decode, encode = f'cc_{name}_decode', f'cc_{name}_encode'
    cases: List[Tuple[str, bytes]] = [('short', payload[:-1])]
    for field in message.fields:
        start, end = field.offset, field.offset + field.size
        if field.nonzero or field.enumeration is not None:
            zero = bytes(field.size)
            cases.append((f'{field.name}.zero', payload[:start] + zero + payload[end:]))
        if field.enumeration is not None:
            cases.append((f'{field.name}.undeclared', payload[:start] + b'\xff' + payload[end:]))
        if field.kind == 'bool':
            cases.append((f'{field.name}.two', payload[:start] + b'\x02' + payload[end:]))
        if field.bits and len(field.bits) < 8 * field.size:
            spare = (1 << len(field.bits)).to_bytes(field.size, 'little')
            cases.append((f'{field.name}.spare', payload[:start] + spare + payload[end:]))
    lines = []
    for case, wire in cases:
        lines += [
            '    {',
            f'        static const uint8_t wire[] = {_bytes(wire) if wire else "{0}"};',
            f'        {type_name(name)} msg;',
            f'        printf("refused {name}:{case} %d\\n", '
            f'!{decode}(wire, (uint8_t){len(wire)}u, &msg));',
            '    }',
        ]
    for field in message.fields:
        bad = []
        if field.scale is not None:
            high = (field.raw_bounds[1] + 2) * field.scale
            bad = [('nan', 'NAN'), ('high', f'{high!r}f')]
        elif field.nonzero:
            bad = [('zero', '0')]
        elif field.enumeration is not None:
            bad = [('unknown', macro(field.enumeration.name, 'unknown'))]
        for case, literal in bad:
            lines += [
                '    {', f'        {type_name(name)} msg;', '        memset(&msg, 0, sizeof msg);',
            ]
            for other in message.fields:
                assignment = _literal(message, other, values[other.name])
                lines += [f'        {line}' for line in assignment]
            lines += [
                f'        msg.{field.name} = {literal};',
                f'        uint8_t data[{macro(name, "size")}];',
                f'        printf("refused {name}:encode.{field.name}.{case} %d\\n", '
                f'!{encode}(&msg, data));',
                '    }',
            ]
    return lines


@pytest.fixture(scope='module')
def harness_output(
    catalog: Catalog,
    samples: Dict[str, List[Dict[str, object]]],
    tmp_path_factory: pytest.TempPathFactory,
) -> List[str]:
    """Compile the generated codec with a harness under the firmware flags, and run it."""
    directory = tmp_path_factory.mktemp('c')
    write_c(catalog, str(directory))
    (directory / 'harness.c').write_text(_harness(catalog, samples))
    program = directory / 'harness'
    _run([
        _compiler('cc'), *FIRMWARE_FLAGS, '-I', str(directory), '-o', str(program),
        str(directory / 'harness.c'), str(directory / SOURCE_NAME), '-lm',
    ])
    return _run([str(program)]).splitlines()


def test_generation_is_deterministic(catalog: Catalog) -> None:
    """The same catalogue always gives the same files, stamped with its fingerprint."""
    header, source = generate_c(catalog)
    assert (header, source) == generate_c(catalog)
    assert f'0x{catalog.fingerprint:08X}u' in header
    assert 'Do not edit' in header and 'Do not edit' in source
    assert member_type(catalog.message('motors_heartbeat'),
                       catalog.message('motors_heartbeat').field('status')) == (
        'cc_motors_heartbeat_status_t')


def test_c_encodes_the_bytes_python_encodes(
    catalog: Catalog,
    samples: Dict[str, List[Dict[str, object]]],
    harness_output: List[str],
) -> None:
    """Firmware and Pi put the same bytes on the bus for the same values."""
    encoded = {
        line.split()[1]: line.split()[2:] for line in harness_output if line.startswith('encode ')
    }
    for name, variants in samples.items():
        for variant, values in enumerate(variants):
            expected = catalog.message(name).encode(values).hex(' ').upper().split()
            assert encoded[f'{name}#{variant}'] == expected, name


def test_c_decodes_what_python_encodes(
    catalog: Catalog,
    samples: Dict[str, List[Dict[str, object]]],
    harness_output: List[str],
) -> None:
    """Firmware and Pi read the same values from the same bytes."""
    decoded = {
        line.split()[1]: line.split()[2:] for line in harness_output if line.startswith('decode ')
    }
    for name, variants in samples.items():
        message = catalog.message(name)
        for variant, values in enumerate(variants):
            printed = decoded[f'{name}#{variant}']
            assert printed != ['refused'], name
            python = message.decode(message.encode(values))
            for field, text in zip(message.fields, printed):
                value = python[field.name]
                if field.scale is not None:
                    assert isinstance(value, float)
                    assert math.isclose(float(text), value, rel_tol=1e-6, abs_tol=1e-9), (
                        name, field.name)
                elif field.enumeration is not None:
                    assert isinstance(value, str)
                    assert int(text) == field.enumeration.values[value], (name, field.name)
                elif field.bits:
                    assert isinstance(value, frozenset)
                    mask = sum(1 << i for i, bit in enumerate(field.bits) if bit in value)
                    assert int(text) == mask, (name, field.name)
                else:
                    assert isinstance(value, int)
                    assert int(text) == value, (name, field.name)


def test_c_refuses_what_python_refuses(harness_output: List[str]) -> None:
    """Short payloads, reserved zeros, undeclared codes and unfit values, on both sides."""
    refusals = [line.split() for line in harness_output if line.startswith('refused ')]
    assert len(refusals) > 40
    accepted = [case for _, case, verdict in refusals if verdict != '1']
    assert accepted == []


def test_c_limits_are_the_field_range(catalog: Catalog, harness_output: List[str]) -> None:
    """A firmware saturating at a field's MIN or MAX sends that field's extreme raw value."""
    limits = {
        line.split()[1]: line.split()[2:] for line in harness_output if line.startswith('limit ')
    }
    checked = 0
    for message in catalog.messages.values():
        for field in message.fields:
            if field.scale is None:
                continue
            for end, raw in zip(('min', 'max'), field.raw_bounds):
                wire = raw.to_bytes(field.size, 'little', signed=field.signed)
                assert limits[f'{message.name}.{field.name}.{end}'] == (
                    wire.hex(' ').upper().split()), (message.name, field.name, end)
                checked += 1
    assert checked > 40


def test_header_is_readable_from_cpp(catalog: Catalog, tmp_path: Path) -> None:
    """The firmware's GoogleTest suites include the header from C++."""
    write_c(catalog, str(tmp_path))
    unit = tmp_path / 'check.cpp'
    unit.write_text(
        f'extern "C" {{\n#include "{HEADER_NAME}"\n}}\n'
        'int main() { cc_motion_goto_t goto_msg{}; return goto_msg.txn; }\n')
    _run([
        _compiler('c++'), '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsyntax-only',
        '-I', str(tmp_path), str(unit),
    ])


def test_unchanged_files_are_not_rewritten(catalog: Catalog, tmp_path: Path) -> None:
    """The firmware build regenerates on every configure without recompiling for nothing."""
    header, source = (Path(path) for path in write_c(catalog, str(tmp_path)))
    stamps = header.stat().st_mtime_ns, source.stat().st_mtime_ns
    write_c(catalog, str(tmp_path))
    assert (header.stat().st_mtime_ns, source.stat().st_mtime_ns) == stamps

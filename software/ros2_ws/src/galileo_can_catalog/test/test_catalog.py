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

"""Rules of the wire format, checked on the shipped catalogue and on broken ones."""

import copy
from pathlib import Path
from typing import Any, Callable, Dict

from galileo_can_catalog import (
    Catalog,
    CatalogError,
    installed_catalog_path,
    parse_catalog,
)
from galileo_can_catalog.catalog import frame_bits
import pytest


def test_shipped_catalogue_leaves_room_on_the_bus(catalog: Catalog) -> None:
    """The motor and actuator boards must leave room on the bus to the match I/O board."""
    assert all(message.size <= 8 for message in catalog.messages.values())
    assert catalog.bus_load() < 0.10
    assert frame_bits(8) == 135
    assert frame_bits(0) == 55


def test_identifiers_carry_class_node_and_index(catalog: Catalog) -> None:
    """The lower identifier wins arbitration: the class leads, for every board alike."""
    for message in catalog.messages.values():
        node = catalog.nodes[message.node]
        assert message.identifier == message.priority.code << 8 | node << 4 | message.index
        assert message.identifier < 0x7F0
    assert catalog.message('drive_grant').identifier < min(
        message.identifier for message in catalog.messages.values()
        if message.name != 'drive_grant'
    )


def test_the_pi_sends_only_grants_and_commands(catalog: Catalog) -> None:
    """A board never commands; the Pi never reports state."""
    for message in catalog.messages.values():
        pi_classes = ('grant', 'command')
        assert (message.priority.name in pi_classes) == (message.sender == 'pi')


def test_split_commands_name_their_first_frame(catalog: Catalog) -> None:
    """A motion needs its caps, a declaration its envelope, both of the same transaction."""
    for name in ('motion_goto', 'motion_rotate', 'motion_translate', 'motion_dock'):
        completes = catalog.message(name).completes
        assert completes is not None
        assert (completes.message, completes.key) == ('motion_caps', 'txn')
    completes = catalog.message('pose_declare').completes
    assert completes is not None
    assert (completes.message, completes.key) == ('pose_bounds', 'req')


def test_actuator_board_speaks_on_its_own_node(catalog: Catalog) -> None:
    """Each board reads only its node: the actuator frames never reach the motor board."""
    actuators = [message for message in catalog.messages.values() if message.node == 'actuators']
    assert {message.name for message in actuators} >= {
        'actuators_link_open', 'actuators_link_ack', 'lift_target', 'plate_target',
        'vacuum_set', 'lift_state', 'plate_state', 'vacuum_state', 'actuators_heartbeat',
        'actuators_identity', 'actuators_health'}
    node = catalog.nodes['actuators']
    assert all(message.identifier >> 4 & 0xF == node for message in actuators)
    # The six circuits, set and echoed in the same order (ADR-069).
    circuits = [field.name for field in catalog.message('vacuum_set').fields]
    assert circuits == [field.name for field in catalog.message('vacuum_state').fields]
    assert len(circuits) == 6
    # Its liveness is the Pi's periodic vacuum_set (ADR-069).
    assert catalog.message('vacuum_set').period is not None


def test_limits_round_down_and_error_bounds_round_up(catalog: Catalog) -> None:
    """Quantization may never raise a limit nor shrink an error bound."""
    down = {
        'drive_grant': ('duration',),
        'motion_caps': ('linear_speed', 'angular_speed', 'linear_acceleration',
                        'angular_acceleration'),
        'motors_profile': ('linear_speed', 'angular_speed', 'linear_acceleration',
                           'angular_acceleration'),
        'motors_docking': ('max_approach',),
        # A docking span that rounds never widens: its bounds move inwards.
        'motion_dock': ('span_max',),
    }
    up = {
        'pose_bounds': ('x', 'y', 'theta'),
        'estimate_bounds': ('x', 'y', 'theta'),
        'estimate_sigma': ('x', 'y', 'theta'),
        'motion_dock': ('span_min',),
    }
    for expected, table in (('down', down), ('up', up)):
        for message, fields in table.items():
            for field in fields:
                assert catalog.message(message).field(field).rounding == expected


def test_installed_catalogue_is_the_source(catalog: Catalog) -> None:
    """The bridge reads the installed copy: it must be this one."""
    source = Path(__file__).resolve().parents[1] / 'config' / 'catalog.yaml'
    assert Path(installed_catalog_path()).read_text() == source.read_text()


MINIMAL: Dict[str, Any] = {
    'bus': {'bitrate': 500000},
    'classes': {
        'command': {'code': 1, 'sender': 'pi'},
        'reply': {'code': 2, 'sender': 'board'},
    },
    'nodes': {'motors': 1},
    'enums': {'verdict': {'unknown': 0, 'done': 1}},
    'messages': {
        'ask': {
            'node': 'motors', 'class': 'command', 'index': 0,
            'fields': [{'name': 'req', 'type': 'u8', 'nonzero': True}],
        },
        'go': {
            'node': 'motors', 'class': 'command', 'index': 1,
            'completes': {'message': 'ask', 'key': 'req'},
            'description': 'Moves.',
            'fields': [
                {'name': 'req', 'type': 'u8', 'nonzero': True},
                {'name': 'x', 'type': 'i16', 'scale': 0.001, 'unit': 'm'},
            ],
        },
        'done': {
            'node': 'motors', 'class': 'reply', 'index': 0, 'period': 0.1,
            'fields': [
                {'name': 'verdict', 'type': 'enum', 'enum': 'verdict'},
                {'name': 'status', 'type': 'flags8', 'bits': ['ready', 'moving']},
            ],
        },
    },
}


def _field(document: Dict[str, Any], message: str, position: int) -> Dict[str, Any]:
    field: Dict[str, Any] = document['messages'][message]['fields'][position]
    return field


BROKEN: Dict[str, Callable[[Dict[str, Any]], None]] = {
    'unknown extra': lambda d: d.update(extra=1),
    'do not fit a classic frame': lambda d: d['messages']['go']['fields'].extend([
        {'name': 'a', 'type': 'i32'}, {'name': 'b', 'type': 'i32'}]),
    'is taken by ask': lambda d: d['messages']['done'].update({'class': 'command'}),
    'code 1 is taken by command': lambda d: d['classes']['reply'].update(code=1),
    "'boss' is not one of pi, board": lambda d: d['classes']['reply'].update(sender='boss'),
    'not an integer in [1, 14]': lambda d: d['nodes'].update(motors=0),
    'not an integer in [0, 15]': lambda d: d['messages']['done'].update(index=16),
    'zero must be reserved': lambda d: d['enums'].update(verdict={'done': 1, 'failed': 2}),
    'declares no value': lambda d: d['enums'].update(verdict={'unknown': 0}),
    'no field uses it': lambda d: d['enums'].update(spare={'unknown': 0, 'one': 1}),
    "'scale' does not apply": lambda d: d['messages']['done']['fields'].append(
        {'name': 'flag', 'type': 'bool', 'scale': 0.1, 'unit': 'm'}),
    "'unit' does not apply": lambda d: _field(d, 'ask', 0).update(unit='m'),
    'needs its unit': lambda d: _field(d, 'go', 1).pop('unit'),
    "'round' does not apply": lambda d: _field(d, 'ask', 0).update(round='up'),
    "'sideways' is not one of nearest": lambda d: _field(d, 'go', 1).update(round='sideways'),
    "'nonzero' does not apply": lambda d: _field(d, 'go', 1).update(nonzero=True),
    "enum 'missing' is not declared": lambda d: _field(d, 'done', 0).update(enum='missing'),
    'do not fit flags8': lambda d: _field(d, 'done', 1).update(
        bits=[f'b{i}' for i in range(9)]),
    'a bit appears twice': lambda d: _field(d, 'done', 1).update(bits=['ready', 'ready']),
    "'req' appears twice": lambda d: d['messages']['ask']['fields'].append(
        {'name': 'req', 'type': 'u8'}),
    'lower_snake_case': lambda d: _field(d, 'go', 1).update(name='Position'),
    "'int' is a C, C++ or Python keyword": lambda d: _field(d, 'go', 1).update(name='int'),
    "'class' is a C, C++ or Python keyword": lambda d: _field(d, 'go', 1).update(name='class'),
    "'nothing' is not another message": lambda d: d['messages']['go'].update(
        completes={'message': 'nothing', 'key': 'req'}),
    'req differs between go and ask': lambda d: _field(d, 'go', 0).update(type='u16'),
    'ask must have the lower identifier': lambda d: d['messages']['ask'].update(index=2),
    'another node or comes from another sender': lambda d: d['messages']['go'].update(
        completes={'message': 'done', 'key': 'req'}),
    'not finite and positive': lambda d: d['messages']['done'].update(period=0),
    "type 'f32' is not one of": lambda d: _field(d, 'go', 1).update(type='f32'),
    'unknown scael': lambda d: _field(d, 'go', 1).update(scael=0.1),
    'bus.bitrate': lambda d: d['bus'].update(bitrate=True),
}


def test_minimal_catalogue_is_valid() -> None:
    """The base of the broken cases must itself load."""
    catalog = parse_catalog(copy.deepcopy(MINIMAL))
    assert catalog.message('go').identifier == 0x111
    assert catalog.message('done').field('status').size == 1


@pytest.mark.parametrize('problem', sorted(BROKEN))
def test_broken_catalogue_is_refused(problem: str) -> None:
    """Every rule of the wire format refuses the file, and says where and why."""
    document = copy.deepcopy(MINIMAL)
    BROKEN[problem](document)
    with pytest.raises(CatalogError) as error:
        parse_catalog(document)
    assert problem in str(error.value)


def test_fingerprint_follows_the_wire_not_the_documentation() -> None:
    """A description never stops the robot; a layout change always does."""
    reference = parse_catalog(copy.deepcopy(MINIMAL)).fingerprint
    assert 0 <= reference < 1 << 32

    def fingerprint(change: Callable[[Dict[str, Any]], None]) -> int:
        document = copy.deepcopy(MINIMAL)
        change(document)
        return parse_catalog(document).fingerprint

    assert fingerprint(lambda d: d['messages']['go'].update(description='Other.')) == reference
    assert fingerprint(lambda d: _field(d, 'go', 1).update(unit='mm')) == reference
    assert fingerprint(lambda d: _field(d, 'go', 1).update(scale=0.01)) != reference
    assert fingerprint(lambda d: _field(d, 'go', 1).update(round='up')) != reference
    assert fingerprint(lambda d: _field(d, 'go', 1).update(name='y')) != reference
    assert fingerprint(lambda d: d['enums'].update(verdict={'unknown': 0, 'done': 2})) != (
        reference)
    assert fingerprint(lambda d: d['messages']['done'].update(index=3)) != reference

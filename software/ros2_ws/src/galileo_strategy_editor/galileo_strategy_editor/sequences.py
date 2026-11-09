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

"""Pure model of a theme's sequences: ordered actions, some done together (ADR-031)."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import Enum
import html
import math
import re
import textwrap
from typing import Collection, Dict, List, Mapping, Optional, Set
import xml.etree.ElementTree as ElementTree

from galileo_config.configuration import ActuatorConfig
from galileo_config.geometry import normalize_angle, Pose
from galileo_strategy_editor.motion import leg_duration, Motion, ramp
from galileo_strategy_editor.xml_shape import same_structure

# Written into every sequence file the editor writes.
GENERATED_MARK = 'galileo_strategy_editor'
SEQUENCE_NAME = re.compile(r'^[A-Z][A-Za-z0-9]*$')
PARAMETER_NAME = re.compile(r'^[a-z][a-z0-9_]*$')
# A flag of the match memory (ADR-036), as galileo_strategy checks it.
FLAG_NAME = re.compile(r'^[a-z][a-z0-9_]*$')
# A tree node of that name already exists: a sequence cannot take it.
RESERVED = frozenset({
    'Main', 'NavigateTo', 'Translate', 'Rotate', 'Recalibrate', 'MoveActuator', 'Wait',
    'TakeStones', 'PutStones',
    'TimeRemainingAbove', 'IsSide', 'FailedBecause', 'SetFlag', 'FlagIs', 'Sequence',
    'Parallel', 'Fallback',
    'ReactiveSequence', 'ForceSuccess',
    'RetryUntilSuccessful', 'SubTree', 'AlwaysSuccess', 'AlwaysFailure',
})
# Docking and backing off a wall, on top of reaching the approach: an
# allowance, since the contact distance is not known in advance.
RECALIBRATION_ALLOWANCE = 3.0
# A recalibration that names no place docks the nearest edge it can (ADR-055).
NEAREST_WALL = ''


class Kind(Enum):
    """What an action does; values are the leaves of galileo_strategy."""

    GO = 'NavigateTo'
    WAIT = 'Wait'
    TRANSLATE = 'Translate'
    ROTATE = 'Rotate'
    RECALIBRATE = 'Recalibrate'
    ACTUATOR = 'MoveActuator'
    FLAG = 'SetFlag'
    # Stones taken from a quarry or put on a tower or a wall (ADR-042); the
    # Graal is taken like a stone, never held as one (ADR-060).
    TAKE = 'TakeStones'
    PUT = 'PutStones'
    # A short approach until the robot meets what lies ahead, a quarry stack
    # for the gripper (ADR-044), or behind, the Graal's pallet in the bay
    # (ADR-060). Not a leaf: it is written as a contact Translate whose
    # blocked end, the contact sought, succeeds.
    CONTACT = 'Contact'


# Actions naming a place; only GO and RECALIBRATE drive to it.
PLACED = frozenset({Kind.GO, Kind.RECALIBRATE, Kind.TAKE, Kind.PUT})
# Roles of the map element a place must serve to take or put stones there.
STONE_ROLES = {Kind.TAKE: frozenset({'quarry', 'grail'}),
               Kind.PUT: frozenset({'tower', 'wall'})}


MOTIONS = frozenset({Kind.GO, Kind.TRANSLATE, Kind.ROTATE, Kind.RECALIBRATE, Kind.CONTACT})
# Motions that take a pace of robot.yaml (ADR-062); a recalibration docks at
# the board's own docking profile.
PACED = frozenset({Kind.GO, Kind.TRANSLATE, Kind.ROTATE, Kind.CONTACT})


@dataclass(frozen=True)
class Action:
    """One leaf of a sequence."""

    kind: Kind
    # GO, RECALIBRATE, TAKE and PUT: a place of the theme, or "{parameter}".
    target: str = ''
    # WAIT: seconds; TRANSLATE: metres, + forward; ROTATE: radians, counterclockwise;
    # TAKE and PUT: how many stones.
    value: float = 0.0
    actuator: str = ''
    position: str = ''
    # FLAG: the flag of the match memory, raised or lowered.
    flag: str = ''
    raised: bool = True
    # PACED: a pace of robot.yaml, empty for the full profile (ADR-062).
    pace: str = ''
    # Done at the same time as the action before it (a BT Parallel).
    with_previous: bool = False

    @property
    def parameter(self) -> str:
        """Return the parameter the target reads, or an empty string."""
        match = re.fullmatch(r'\{([^{}]+)\}', self.target)
        return match.group(1) if match else ''


@dataclass
class Sequence:
    """A sequence of the theme, as the editor edits it."""

    name: str
    parameters: List[str] = field(default_factory=list)
    # None: written by hand in a shape the editor cannot rewrite; it can still
    # be called from the plan, and is left as it is.
    actions: Optional[List[Action]] = field(default_factory=list)
    description: str = ''
    # File under sequences/ holding it; empty until first saved.
    file: str = ''

    @property
    def editable(self) -> bool:
        return self.actions is not None


def file_name(name: str) -> str:
    """Return the file an editor-made sequence is saved to: GoAndBack -> go_and_back.xml."""
    return re.sub(r'(?<!^)(?=[A-Z])', '_', name).lower() + '.xml'


def groups(actions: List[Action]) -> List[List[Action]]:
    """Split actions into what runs one after the other, each group together."""
    found: List[List[Action]] = []
    for action in actions:
        if action.with_previous and found:
            found[-1].append(action)
        else:
            found.append([action])
    return found


# -- reading -------------------------------------------------------------------

def _action(node: ElementTree.Element) -> Optional[Action]:
    try:
        kind = Kind(node.tag)
    except ValueError:
        return None
    if len(node):
        return None
    get = node.get
    pace = str(get('pace', ''))
    try:
        if kind is Kind.GO:
            return Action(kind, target=str(get('target', '')), pace=pace)
        if kind is Kind.RECALIBRATE:
            return Action(kind, target=str(get('target', '')))
        if kind in STONE_ROLES:
            return Action(kind, target=str(get('place', '')), value=int(get('count', '1')))
        if kind is Kind.WAIT:
            return Action(kind, value=float(str(get('seconds'))))
        if kind is Kind.TRANSLATE:
            # A contact approach is only read with its Fallback, as CONTACT.
            if get('contact', 'false') != 'false':
                return None
            return Action(kind, value=float(str(get('distance'))), pace=pace)
        if kind is Kind.ROTATE:
            return Action(kind, value=float(str(get('angle'))), pace=pace)
        if kind is Kind.FLAG:
            value = get('value', 'true')
            if value not in ('true', 'false'):
                return None
            return Action(kind, flag=str(get('flag', '')), raised=value == 'true')
        return Action(kind, actuator=str(get('actuator', '')), position=str(get('position', '')))
    except ValueError:
        return None


def _contact(node: ElementTree.Element) -> Optional[Action]:
    """Read a contact approach: a contact Translate, else a blocked end."""
    if len(node) != 2 or node.attrib:
        return None
    drive, blocked = node
    if (drive.tag != 'Translate' or len(drive) or drive.get('contact') != 'true'
            or blocked.tag != 'FailedBecause' or len(blocked)
            or blocked.get('reason') != 'blocked'):
        return None
    try:
        return Action(Kind.CONTACT, value=float(str(drive.get('distance'))),
                      pace=str(drive.get('pace', '')))
    except ValueError:
        return None


def _actions(tree: ElementTree.Element) -> Optional[List[Action]]:
    """Return the actions of a tree in the editor's shape, or None."""
    if len(tree) != 1 or tree[0].tag != 'Sequence':
        return None
    actions: List[Action] = []
    for node in tree[0]:
        if node.tag == 'Fallback':
            contact = _contact(node)
            if contact is None:
                return None
            actions.append(contact)
            continue
        if node.tag == 'Parallel':
            members = [_action(child) for child in node]
            together = (
                len(members) >= 2 and node.get('failure_count') == '1'
                and node.get('success_count') == str(len(members))
            )
            if not together or any(member is None for member in members):
                return None
            actions.extend(
                replace(member, with_previous=index > 0)
                for index, member in enumerate(members) if member is not None
            )
            continue
        action = _action(node)
        if action is None:
            return None
        actions.append(action)
    return actions


def _description(text: str) -> str:
    match = re.search(r'<!--(.*?)-->', text.split('<root', 1)[0], re.DOTALL)
    if match is None:
        return ''
    lines = [
        line.strip() for line in match.group(1).splitlines()
        if line.strip() and GENERATED_MARK not in line
    ]
    return ' '.join(lines)


def parse_sequences(text: str, file: str = '') -> List[Sequence]:
    """
    Read one file of sequences/: every subtree it defines, with its parameters.

    A file holding a single subtree of the editor's shape is editable; any
    other is kept as written, its subtrees callable but not rewritten.
    """
    try:
        root = ElementTree.fromstring(text)
    except ElementTree.ParseError:
        return []
    parameters: Dict[str, List[str]] = {
        str(model.get('ID')): [str(port.get('name')) for port in model.iter('input_port')]
        for model in root.iter('SubTree') if model.get('ID')
    }
    trees = root.findall('BehaviorTree')
    single = len(trees) == 1
    sequences = [
        Sequence(
            name=str(tree.get('ID')),
            parameters=parameters.get(str(tree.get('ID')), []),
            actions=_actions(tree) if single else None,
            description=_description(text) if single else '',
            file=file,
        )
        for tree in trees if tree.get('ID')
    ]
    for sequence in sequences:
        if sequence.editable and not same_structure(text, render_sequence(sequence)):
            sequence.actions = None
    return sequences


# -- writing -------------------------------------------------------------------

def _paced(action: Action) -> str:
    return f' pace="{html.escape(action.pace)}"' if action.pace else ''


def _leaf(action: Action) -> str:
    kind = action.kind
    if kind is Kind.RECALIBRATE and action.target == NEAREST_WALL:
        return f'<{kind.value}/>'
    if kind in (Kind.GO, Kind.RECALIBRATE):
        attributes = f'target="{html.escape(action.target)}"'
    elif kind in STONE_ROLES:
        attributes = f'place="{html.escape(action.target)}"' + (
            '' if action.value == 1 else f' count="{int(action.value)}"')
    elif kind is Kind.WAIT:
        attributes = f'seconds="{action.value:g}"'
    elif kind is Kind.TRANSLATE:
        attributes = f'distance="{action.value:g}"'
    elif kind is Kind.ROTATE:
        attributes = f'angle="{round(action.value, 4):g}"'
    elif kind is Kind.FLAG:
        attributes = f'flag="{html.escape(action.flag)}"' + (
            '' if action.raised else ' value="false"')
    else:
        attributes = (f'actuator="{html.escape(action.actuator)}" '
                      f'position="{html.escape(action.position)}"')
    return f'<{kind.value} {attributes}{_paced(action) if kind in PACED else ""}/>'


def render_sequence(sequence: Sequence) -> str:
    """Write the file of one editor-made sequence, as galileo_strategy reads it."""
    assert sequence.actions is not None, 'a hand-written sequence is never rewritten'
    comment = textwrap.wrap(sequence.description, width=74) if sequence.description else []
    comment.append(f'Written by {GENERATED_MARK}.')
    body = []
    for group in groups(sequence.actions):
        if len(group) == 1 and group[0].kind is Kind.CONTACT:
            body.extend([
                '      <Fallback>',
                f'        <Translate distance="{group[0].value:g}" contact="true"'
                f'{_paced(group[0])}/>',
                '        <FailedBecause reason="blocked"/>',
                '      </Fallback>',
            ])
            continue
        if len(group) == 1:
            body.append(f'      {_leaf(group[0])}')
            continue
        body.append(f'      <Parallel success_count="{len(group)}" failure_count="1">')
        body.extend(f'        {_leaf(action)}' for action in group)
        body.append('      </Parallel>')
    model = ''
    if sequence.parameters:
        ports = '\n'.join(
            f'      <input_port name="{name}"/>' for name in sequence.parameters)
        model = (
            f'  <TreeNodesModel>\n    <SubTree ID="{sequence.name}">\n{ports}\n'
            '    </SubTree>\n  </TreeNodesModel>\n'
        )
    lines = '\n'.join(f'  {line}' for line in comment)
    steps = '\n'.join(body)
    return (
        f'<?xml version="1.0"?>\n<!--\n{lines}\n-->\n<root BTCPP_format="4">\n'
        f'  <BehaviorTree ID="{sequence.name}">\n    <Sequence>\n{steps}\n'
        f'    </Sequence>\n  </BehaviorTree>\n{model}</root>\n'
    )


# -- checking ------------------------------------------------------------------

def _stone_problem(kind: Kind, place: str, roles: Mapping[str, str]) -> Optional[str]:
    """Say why stones cannot be taken or put at ``place``, or None."""
    role = roles.get(place, '')
    if role in STONE_ROLES[kind]:
        return None
    where = f'« {place} » ' + (f'sert un élément {role}' if role else 'ne sert aucun élément')
    wanted = 'une carrière ou le Graal' if kind is Kind.TAKE else 'une tour ou un mur'
    return f'{where}, il faut {wanted}'


def actuator_problem(
    actuator: str, position: str, actuators: Mapping[str, ActuatorConfig],
) -> Optional[str]:
    """Say why ``actuator`` cannot be put in ``position`` (ADR-033), or None."""
    config = actuators.get(actuator)
    if config is None:
        return f'actionneur inconnu « {actuator} »'
    if position not in config.positions:
        return f'{actuator} n’a pas de position « {position} »'
    return None


def sequence_problems(
    sequence: Sequence, places: Mapping[str, Pose], walls: Mapping[str, str],
    actuators: Mapping[str, ActuatorConfig], roles: Optional[Mapping[str, str]] = None,
    paces: Collection[str] = (),
) -> List[str]:
    """
    Return what would make galileo_strategy refuse the sequence, or play it wrong.

    ``roles`` gives the role of the map element each place serves (ADR-040),
    ``paces`` the paces of robot.yaml a motion may name (ADR-062).
    """
    roles = roles or {}
    where = f'séquence {sequence.name}'
    found = []
    if not SEQUENCE_NAME.match(sequence.name) or sequence.name in RESERVED:
        found.append(f'{where} : nom refusé (une majuscule, puis lettres et chiffres)')
    for parameter in sequence.parameters:
        if not PARAMETER_NAME.match(parameter):
            found.append(f'{where} : paramètre « {parameter} » mal nommé')
    if len(set(sequence.parameters)) != len(sequence.parameters):
        found.append(f'{where} : un paramètre est déclaré deux fois')
    if sequence.actions is None:
        return found
    if not sequence.actions:
        found.append(f'{where} : aucune action')
    for index, action in enumerate(sequence.actions, start=1):
        step = f'{where}, action {index}'
        if action.pace and action.pace not in paces:
            found.append(f'{step} : allure inconnue « {action.pace} »')
        if action.kind is Kind.RECALIBRATE and action.target == NEAREST_WALL:
            continue
        if action.kind in PLACED:
            parameter = action.parameter
            if parameter and parameter not in sequence.parameters:
                found.append(f'{step} : paramètre « {parameter} » non déclaré')
            elif not parameter and action.target not in places:
                found.append(f'{step} : lieu inconnu « {action.target} »')
            elif (not parameter and action.kind is Kind.RECALIBRATE
                  and action.target not in walls):
                found.append(f'{step} : « {action.target} » ne nomme aucun mur')
            elif not parameter and action.kind in STONE_ROLES:
                problem = _stone_problem(action.kind, action.target, roles)
                if problem:
                    found.append(f'{step} : {problem}')
            if action.kind in STONE_ROLES and (
                    action.value < 1 or action.value != int(action.value)):
                found.append(f'{step} : un nombre entier de pierres, au moins une')
        elif action.kind is Kind.WAIT and action.value < 0.0:
            found.append(f'{step} : attente négative')
        elif action.kind is Kind.CONTACT and action.value == 0.0:
            found.append(f'{step} : une approche au contact avance ou recule')
        elif action.kind is Kind.FLAG and not FLAG_NAME.match(action.flag):
            found.append(f'{step} : drapeau « {action.flag} » mal nommé')
        elif action.kind is Kind.ACTUATOR:
            problem = actuator_problem(action.actuator, action.position, actuators)
            if problem:
                found.append(f'{step} : {problem}')
    for group in groups(sequence.actions):
        if sum(action.kind in MOTIONS for action in group) > 1:
            found.append(f'{where} : deux déplacements en même temps')
        if len(group) > 1 and any(action.kind is Kind.CONTACT for action in group):
            found.append(f'{where} : une approche au contact se fait seule')
        names = [action.actuator for action in group if action.kind is Kind.ACTUATOR]
        if len(set(names)) != len(names):
            found.append(f'{where} : deux commandes du même actionneur en même temps')
    return found


def call_problems(
    sequence: Optional[Sequence], name: str, given: Mapping[str, str],
    places: Mapping[str, Pose], walls: Mapping[str, str],
    roles: Optional[Mapping[str, str]] = None,
) -> List[str]:
    """Return what is wrong with calling ``name`` with the places ``given``."""
    roles = roles or {}
    if sequence is None:
        return [f'séquence inconnue « {name} »']
    found = []
    if set(given) != set(sequence.parameters):
        found.append(f'{name} attend {", ".join(sequence.parameters) or "aucun lieu"}')
    for parameter, place in given.items():
        if place not in places:
            found.append(f'{name} : lieu inconnu « {place} »')
    for action in sequence.actions or ():
        place = given.get(action.parameter, '')
        if action.kind is Kind.RECALIBRATE and place in places and place not in walls:
            found.append(f'{name} se recale depuis « {place} », qui ne nomme aucun mur')
        if action.kind in STONE_ROLES and place in places:
            problem = _stone_problem(action.kind, place, roles)
            if problem:
                found.append(f'{name} : {problem}')
    return found


# -- timing and route ----------------------------------------------------------

def bind(actions: List[Action], given: Mapping[str, str]) -> List[Action]:
    """Replace each parameter by the place a call gives it."""
    return [
        replace(action, target=given.get(action.parameter, action.target))
        if action.parameter else action
        for action in actions
    ]


def _drives_to_place(action: Action) -> bool:
    """Return whether ``action`` drives to a place it names."""
    return action.kind is Kind.GO or (
        action.kind is Kind.RECALIBRATE and action.target != NEAREST_WALL)


def route(actions: List[Action]) -> List[str]:
    """Places the actions drive to, in order."""
    return [action.target for action in actions if _drives_to_place(action)]


def carried(
    actions: List[Action], pumps: Mapping[str, ActuatorConfig], on: Set[str],
) -> List[bool]:
    """
    Return whether each place of ``route(actions)`` is reached carrying (ADR-047).

    ``on`` holds the pumps switched on so far; it is left as the actions leave it.
    """
    found = []
    for action in actions:
        if action.kind is Kind.ACTUATOR and action.actuator in pumps:
            value = pumps[action.actuator].positions.get(action.position)
            if value is not None:
                (on.add if value > 0.0 else on.discard)(action.actuator)
        elif _drives_to_place(action):
            found.append(bool(on))
    return found


@dataclass
class Robot:
    """Where the timeline believes the robot and its actuators are."""

    pose: Pose
    actuators: Dict[str, float]
    # The match memory as the plan would leave it (ADR-036).
    flags: Dict[str, bool] = field(default_factory=dict)


def _perform(
    action: Action, robot: Robot, places: Mapping[str, Pose], motion: Motion,
    actuators: Mapping[str, ActuatorConfig],
) -> float:
    """Advance ``robot`` through one action and return how long it took."""
    here = robot.pose
    if action.kind is Kind.WAIT:
        return max(0.0, action.value)
    if action.kind is Kind.FLAG:
        robot.flags[action.flag] = action.raised
        return 0.0
    if action.kind in STONE_ROLES:
        # A record on the believed table: no time on the robot's side.
        return 0.0
    # A pump on may hold a stone: slower, and wider to turn (ADR-047); a
    # pace slows it further (ADR-062).
    motion = motion.under(robot.actuators).paced(action.pace)
    if action.kind is Kind.RECALIBRATE and action.target == NEAREST_WALL:
        # Where navigation would dock among the initial stones; the match
        # may choose otherwise, with stones moved.
        dock = motion.roads.nearest_dock(here) if motion.roads is not None else None
        if dock is None:
            return RECALIBRATION_ALLOWANCE
        robot.pose = dock
        return leg_duration(here, dock, motion) + RECALIBRATION_ALLOWANCE
    if action.kind in (Kind.GO, Kind.RECALIBRATE):
        target = places.get(action.target)
        if target is None:
            return 0.0
        robot.pose = target
        extra = RECALIBRATION_ALLOWANCE if action.kind is Kind.RECALIBRATE else 0.0
        return leg_duration(here, target, motion) + extra
    if action.kind in (Kind.TRANSLATE, Kind.CONTACT):
        # A contact approach may end sooner: timed at its full length.
        robot.pose = Pose(
            here.x + action.value * math.cos(here.theta),
            here.y + action.value * math.sin(here.theta), here.theta)
        return ramp(action.value, motion.v_max, motion.linear_accel)
    if action.kind is Kind.ROTATE:
        robot.pose = Pose(here.x, here.y, normalize_angle(here.theta + action.value))
        return ramp(action.value, motion.w_max, motion.angular_accel)
    config = actuators.get(action.actuator)
    if config is None or action.position not in config.positions:
        return 0.0
    target_value = config.positions[action.position]
    start = robot.actuators.get(action.actuator, config.positions[config.initial])
    robot.actuators[action.actuator] = target_value
    return config.travel_time(start, target_value)


def perform(
    actions: List[Action], robot: Robot, places: Mapping[str, Pose], motion: Motion,
    actuators: Mapping[str, ActuatorConfig],
) -> float:
    """Advance ``robot`` through bound actions; a group lasts as long as its longest."""
    total = 0.0
    for group in groups(actions):
        start, finals, longest = robot.pose, [], 0.0
        for action in group:
            robot.pose = start
            longest = max(longest, _perform(action, robot, places, motion, actuators))
            if action.kind in MOTIONS:
                finals.append(robot.pose)
        robot.pose = finals[-1] if finals else start
        total += longest
    return total


def initial_actuators(actuators: Mapping[str, ActuatorConfig]) -> Dict[str, float]:
    """Return where every actuator starts a match."""
    return {name: config.positions[config.initial] for name, config in actuators.items()}


def describe(action: Action) -> str:
    """Say an action in the operator's words."""
    kind = action.kind
    pace = f', allure {action.pace}' if action.pace else ''
    if kind is Kind.GO:
        return f'Aller à {action.target}{pace}'
    if kind is Kind.WAIT:
        return f'Attendre {action.value:g} s'
    if kind is Kind.TRANSLATE:
        way = 'Avancer' if action.value >= 0 else 'Reculer'
        return f'{way} de {abs(action.value) * 100:g} cm{pace}'
    if kind is Kind.CONTACT:
        way = 'Avancer' if action.value >= 0 else 'Reculer'
        return f'{way} jusqu’au contact, {abs(action.value) * 100:g} cm au plus{pace}'
    if kind is Kind.ROTATE:
        return f'Tourner de {math.degrees(action.value):+.0f}°{pace}'
    if kind is Kind.RECALIBRATE:
        if action.target == NEAREST_WALL:
            return 'Se recaler contre le mur le plus proche'
        return f'Se recaler depuis {action.target}'
    if kind is Kind.FLAG:
        return f'{"Lever" if action.raised else "Baisser"} le drapeau {action.flag}'
    if kind in STONE_ROLES:
        count = int(action.value)
        stones = f'{count} pierre{"s" if count > 1 else ""}'
        return (f'Noter {stones} prise{"s" if count > 1 else ""} à {action.target}'
                if kind is Kind.TAKE else f'Noter {stones} posée{"s" if count > 1 else ""} '
                f'sur {action.target}')
    return f'{action.actuator} → {action.position}'


def flags_set(actions: List[Action]) -> List[str]:
    """Return the flags the actions raise or lower, in order."""
    return [action.flag for action in actions if action.kind is Kind.FLAG]

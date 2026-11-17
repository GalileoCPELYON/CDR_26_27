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

"""Pure model of a strategy theme: named places, a match plan, its timing."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from typing import Callable, Dict, List, Mapping, Optional, Set, Tuple
import xml.etree.ElementTree as ElementTree

from galileo_config.configuration import ActuatorConfig
from galileo_config.geometry import Pose
from galileo_strategy_editor.motion import leg_duration, Motion
from galileo_strategy_editor.sequences import (
    Action,
    actuator_problem,
    bind,
    call_problems,
    carried,
    FLAG_NAME,
    flags_set,
    initial_actuators,
    Kind,
    perform,
    Robot,
    route,
    Sequence,
)
from galileo_strategy_editor.xml_shape import same_structure
import yaml  # type: ignore[import-untyped]


# Written into every generated tree: the editor only rewrites trees it made.
GENERATED_MARK = 'galileo_strategy_editor'
HOME_DEFAULT = 'start'
# Placeholder of a tour without steps: a Sequence needs a child.
EMPTY_TOUR = 'nothing_to_do'


# Attributes of a SubTree call that are not places given to its parameters.
CALL_ATTRIBUTES = frozenset({'ID', 'name', '_autoremap'})


# A step retries at most this often: beyond, the match clock is better spent
# elsewhere.
MAX_RETRIES = 3
RETRY_WAIT = 2.0

# (flag, raised): a flag of the match memory standing raised or lowered.
FlagState = Tuple[str, bool]
# (actuator, position): an actuator put in one of its named positions (ADR-033).
ActuatorMove = Tuple[str, str]


@dataclass(frozen=True)
class Step:
    """
    One step of the tour: go to a named place, wait, or play a sequence.

    Its decisions (ADR-036) are all optional: play it only while time remains
    and flags stand as given, try it again while it fails blocked, play
    another step instead if it still fails, and raise or lower flags once it
    succeeded. A step that does not play, or fails anyway, is skipped.
    """

    target: str = ''
    seconds: float = 0.0
    # A sequence of the theme (ADR-031), with the place given to each parameter.
    sequence: str = ''
    places: Tuple[Tuple[str, str], ...] = ()
    # Played only while more than this remains of the match; 0: always.
    time_above: float = 0.0
    # Played only when each flag stands as given.
    when: Tuple[FlagState, ...] = ()
    # Tried again this often while it fails blocked, after waiting.
    retries: int = 0
    retry_wait: float = RETRY_WAIT
    # Played instead when it still failed; a step without decisions.
    otherwise: Optional['Step'] = None
    # Flags set once it, or what it was replaced by, succeeded.
    then: Tuple[FlagState, ...] = ()

    @property
    def is_wait(self) -> bool:
        return not self.target and not self.sequence

    @property
    def is_call(self) -> bool:
        return bool(self.sequence)

    @property
    def given(self) -> Dict[str, str]:
        return dict(self.places)

    @property
    def plain(self) -> 'Step':
        """Return what the step does, without its decisions."""
        return Step(self.target, self.seconds, self.sequence, self.places)

    @property
    def decides(self) -> bool:
        return self != self.plain

    def action_label(self) -> str:
        """Say what the step does."""
        if self.is_call:
            places = ', '.join(place for _, place in self.places)
            return f'{self.sequence} ({places})' if places else self.sequence
        return f'Attendre {self.seconds:g} s' if self.is_wait else f'Aller à {self.target}'

    def label(self) -> str:
        """Say the step and its decisions in the operator's words."""
        return ' · '.join([self.action_label(), *self.decision_labels()])

    def decision_labels(self) -> List[str]:
        """Say each decision of the step, in the order it is taken."""
        parts = []
        if self.time_above > 0.0:
            parts.append(f's’il reste plus de {self.time_above:g} s')
        parts.extend(f'si {flag}' if raised else f'si pas {flag}' for flag, raised in self.when)
        if self.retries:
            parts.append(f'réessaie {self.retries}× si bloqué')
        if self.otherwise is not None:
            parts.append(f'sinon {self.otherwise.action_label()}')
        parts.extend(
            f'{"lève" if raised else "baisse"} {flag}' for flag, raised in self.then)
        return parts


def map_steps(step: Step, change: Callable[[Step], Optional[Step]]) -> Optional[Step]:
    """
    Apply ``change`` to the action of a step and to its alternative.

    ``change`` returns the plain step to keep, or None to drop it: a step whose
    own action is dropped goes, one whose alternative is dropped loses it.
    """
    kept = change(step.plain)
    if kept is None:
        return None
    otherwise = change(step.otherwise) if step.otherwise is not None else None
    return replace(
        step, target=kept.target, seconds=kept.seconds, sequence=kept.sequence,
        places=kept.places, otherwise=otherwise)


@dataclass
class Plan:
    """
    The tree shape the editor writes (the walls theme's shape).

    The tour runs while more than ``home_margin`` seconds remain, a step that
    fails being skipped (an opponent in the way must not end the tour); then
    an actuator may be moved, its failure skipped too, and the robot drives to
    ``home`` (rules E.3).
    """

    steps: List[Step] = field(default_factory=list)
    home: str = HOME_DEFAULT
    home_margin: float = 25.0
    # Moved however the tour ended, the margin included: the walls theme
    # raises its lift, so that a stack the margin caught on the table comes
    # home carried instead of anchoring the robot.
    before_home: Optional[ActuatorMove] = None
    # A sequence that comes home doing something on the way, tried first
    # when its flags allow: the walls theme sets the Graal on its roof
    # (ADR-060). ``home`` if it fails, then ``home_otherwise``, if any.
    home_by: Optional[Step] = None
    home_otherwise: Optional[str] = None


def home_moves(plan: Plan) -> List[Action]:
    """Return what the plan does before driving home, as sequence actions."""
    if plan.before_home is None:
        return []
    actuator, position = plan.before_home
    return [Action(Kind.ACTUATOR, actuator=actuator, position=position)]


def load_points(text: str) -> Dict[str, Pose]:
    """Read a points.yaml document; the schema check stays in galileo_config."""
    document = yaml.safe_load(text) or {}
    return {
        str(name): Pose(float(value['x']), float(value['y']), float(value['theta']))
        for name, value in (document.get('points') or {}).items()
    }


def load_walls(text: str) -> Dict[str, str]:
    """Read the edge each place recalibrates against, where it names one."""
    document = yaml.safe_load(text) or {}
    return {
        str(name): str(value['wall'])
        for name, value in (document.get('points') or {}).items() if 'wall' in value
    }


def load_anchors(text: str) -> Dict[str, str]:
    """Read the map element each place serves, where it names one."""
    document = yaml.safe_load(text) or {}
    return {
        str(name): str(value['at'])
        for name, value in (document.get('points') or {}).items() if 'at' in value
    }


def dump_points(
    points: Dict[str, Pose], walls: Optional[Dict[str, str]] = None,
    anchors: Optional[Dict[str, str]] = None,
) -> str:
    """Write a points.yaml document, yellow side only, keeping each place's edge and element."""
    walls, anchors = walls or {}, anchors or {}
    lines = [
        '# Named places of the theme, yellow side only: galileo_config generates',
        '# blue, and `start` (the start pose of field.yaml) always exists. A place',
        '# `at` an element of game_map (field.yaml) is named after it.',
        f'# Written by {GENERATED_MARK}.',
        'schema_version: 2',
        'points:',
    ]
    for name, pose in points.items():
        wall = f', wall: {walls[name]}' if name in walls else ''
        at = f', at: {anchors[name]}' if name in anchors else ''
        lines.append(
            f'  {name}: {{x: {pose.x:.3f}, y: {pose.y:.3f}, theta: {pose.theta:.4f}{wall}{at}}}',
        )
    return '\n'.join(lines) + '\n'


def _plain(node: ElementTree.Element) -> Optional[Step]:
    """Read a step without decisions, or None."""
    if node.tag == 'NavigateTo' and node.get('target') and not len(node):
        return Step(target=str(node.get('target')))
    if node.tag == 'Wait' and node.get('seconds') and not len(node):
        try:
            return Step(seconds=float(str(node.get('seconds'))))
        except ValueError:
            return None
    if node.tag == 'SubTree' and node.get('ID') and not len(node):
        return Step(sequence=str(node.get('ID')), places=tuple(
            (key, value) for key, value in node.attrib.items() if key not in CALL_ATTRIBUTES
        ))
    return None


def _flag(node: ElementTree.Element) -> Optional[FlagState]:
    value = node.get('value', 'true')
    if not node.get('flag') or value not in ('true', 'false') or len(node):
        return None
    return str(node.get('flag')), value == 'true'


def _attempts(node: ElementTree.Element, when: Tuple[FlagState, ...] = ()) -> Optional[Step]:
    """Read the retries and alternative of a Fallback, around its action."""
    # Each retry and the alternative check the step's flags again, ``when``:
    # the first attempt may have changed them before it failed.
    def guarded(children: List[ElementTree.Element]) -> bool:
        return [_flag(child) if child.tag == 'FlagIs' else None
                for child in children] == list(when)

    if not len(node):
        return None
    action = _plain(node[0])
    if action is None:
        return None
    retries, wait, otherwise = 0, RETRY_WAIT, None
    guards = len(when)
    for index, child in enumerate(node[1:], start=1):
        if child.tag == 'Sequence' and otherwise is None and child[:1] and (
                child[0].tag == 'FailedBecause'):
            if (len(child) != 3 + guards or child[0].get('reason') != 'blocked'
                    or not guarded(list(child)[1:1 + guards])
                    or child[1 + guards].tag != 'Wait'
                    or _plain(child[2 + guards]) != action):
                return None
            again = _plain(child[1 + guards])
            if again is None or (retries and again.seconds != wait):
                return None
            retries, wait = retries + 1, again.seconds
        elif index == len(node) - 1:
            if guards:
                if (child.tag != 'Sequence' or len(child) != 1 + guards
                        or not guarded(list(child)[:guards])):
                    return None
                child = child[guards]
            otherwise = _plain(child)
            if otherwise is None:
                return None
        else:
            return None
    return replace(action, retries=retries, retry_wait=wait, otherwise=otherwise)


def _step(wrapper: ElementTree.Element) -> Optional[Step]:
    """Read one step of the tour, decisions included, or None."""
    # Each step skips its own failure; trees written before did not.
    node = wrapper[0] if wrapper.tag == 'ForceSuccess' and len(wrapper) == 1 else wrapper
    if node.tag == 'Fallback':
        return _attempts(node)
    if node.tag != 'Sequence':
        return _plain(node)
    children = list(node)
    time_above = 0.0
    when: List[FlagState] = []
    then: List[FlagState] = []
    while children and children[0].tag in ('TimeRemainingAbove', 'FlagIs'):
        guard = children.pop(0)
        if guard.tag == 'FlagIs':
            state = _flag(guard)
            if state is None:
                return None
            when.append(state)
        elif time_above == 0.0 and not when:
            try:
                time_above = float(str(guard.get('seconds')))
            except ValueError:
                return None
        else:
            return None
    while children and children[-1].tag == 'SetFlag':
        state = _flag(children.pop())
        if state is None:
            return None
        then.insert(0, state)
    if len(children) != 1:
        return None
    core = (_attempts(children[0], tuple(when)) if children[0].tag == 'Fallback'
            else _plain(children[0]))
    if core is None:
        return None
    return replace(core, time_above=time_above, when=tuple(when), then=tuple(then))


def parse_tree(text: str) -> Optional[Plan]:
    """Return the plan of a tree this editor can edit, or None."""
    try:
        root = ElementTree.fromstring(text)
    except ElementTree.ParseError:
        return None
    tour = root.find('.//ReactiveSequence/Sequence[@name="tour"]')
    margin = root.find('.//ReactiveSequence/TimeRemainingAbove')
    home = root.find('.//RetryUntilSuccessful/NavigateTo')
    if tour is None or margin is None or home is None:
        return None
    move = root.find('./BehaviorTree/Sequence/ForceSuccess/MoveActuator')
    before_home = None if move is None else (move.get('actuator', ''), move.get('position', ''))
    home_by: Optional[Step] = None
    home_otherwise: Optional[str] = None
    ways = root.find('./BehaviorTree/Sequence/Fallback[@name="home"]')
    if ways is not None:
        children = list(ways)
        if children and children[0].tag != 'RetryUntilSuccessful':
            home_by = _home_by(children.pop(0))
            if home_by is None:
                return None
        targets = [goal for child in children for goal in [child.find('NavigateTo')]
                   if goal is not None]
        if not 1 <= len(targets) == len(children) <= 2:
            return None
        home = targets[0]
        if len(targets) == 2:
            home_otherwise = str(targets[1].get('target'))
    steps = []
    for wrapper in tour:
        if wrapper.tag == 'AlwaysSuccess' and wrapper.get('name') == EMPTY_TOUR:
            continue
        step = _step(wrapper)
        if step is None:
            return None
        steps.append(step)
    try:
        home_margin = float(str(margin.get('seconds')))
    except ValueError:
        return None
    plan = Plan(steps=steps, home=str(home.get('target')), home_margin=home_margin,
                before_home=before_home, home_by=home_by, home_otherwise=home_otherwise)
    # Recognizing a few descendants is insufficient: anything omitted by the
    # model must make the whole tree read-only, including legacy semantics.
    return plan if same_structure(text, render_tree(plan)) else None


def _home_by(node: ElementTree.Element) -> Optional[Step]:
    """Read the sequence that comes home, behind its time and flags, or None."""
    when: List[FlagState] = []
    time_above = 0.0
    if node.tag == 'Sequence':
        children = list(node)
        if len(children) > 1 and children[0].tag == 'TimeRemainingAbove':
            try:
                time_above = float(str(children.pop(0).get('seconds')))
            except ValueError:
                return None
        while len(children) > 1 and children[0].tag == 'FlagIs':
            state = _flag(children.pop(0))
            if state is None:
                return None
            when.append(state)
        if len(children) != 1:
            return None
        node = children[0]
    step = _plain(node)
    if step is None or not step.is_call:
        return None
    return replace(step, time_above=time_above, when=tuple(when))


def _home_lines(plan: Plan) -> List[str]:
    """Write the way home: the sequence first, then each place in turn."""
    def going(target: str) -> List[str]:
        return ['<RetryUntilSuccessful num_attempts="3">',
                f'  <NavigateTo target="{target}"/>',
                '</RetryUntilSuccessful>']
    if plan.home_by is None and plan.home_otherwise is None:
        return going(plan.home)
    lines = ['<Fallback name="home">']
    if plan.home_by is not None:
        call = _node(plan.home_by.plain)
        guards = ([f'<TimeRemainingAbove seconds="{plan.home_by.time_above:g}"/>']
                  if plan.home_by.time_above > 0.0 else [])
        guards += [_flag_node('FlagIs', state) for state in plan.home_by.when]
        if guards:
            lines += ['  <Sequence>', *(f'    {line}' for line in guards),
                      f'    {call}', '  </Sequence>']
        else:
            lines.append(f'  {call}')
    for target in (plan.home, plan.home_otherwise):
        if target is not None:
            lines += [f'  {line}' for line in going(target)]
    return lines + ['</Fallback>']


def _node(step: Step) -> str:
    if step.is_call:
        given = ''.join(f' {name}="{place}"' for name, place in step.places)
        return f'<SubTree ID="{step.sequence}"{given}/>'
    if step.is_wait:
        return f'<Wait seconds="{step.seconds:g}"/>'
    return f'<NavigateTo target="{step.target}"/>'


def _flag_node(tag: str, state: FlagState) -> str:
    flag, raised = state
    return f'<{tag} flag="{flag}"' + ('' if raised else ' value="false"') + '/>'


def _step_lines(step: Step) -> List[str]:
    """Write one step, its decisions around its action, from the inside out."""
    core = [_node(step.plain)]
    if step.retries or step.otherwise is not None:
        core = ['<Fallback>', f'  {_node(step.plain)}']
        # The first attempt may have changed the step's flags before it
        # failed: a stack taken, say. Each retry and the alternative check
        # them again.
        guards = [_flag_node('FlagIs', state) for state in step.when]
        for _ in range(step.retries):
            core += [
                '  <Sequence>',
                '    <FailedBecause reason="blocked"/>',
                *(f'    {guard}' for guard in guards),
                f'    <Wait seconds="{step.retry_wait:g}"/>',
                f'    {_node(step.plain)}',
                '  </Sequence>',
            ]
        if step.otherwise is not None and guards:
            core += ['  <Sequence>', *(f'    {guard}' for guard in guards),
                     f'    {_node(step.otherwise)}', '  </Sequence>']
        elif step.otherwise is not None:
            core.append(f'  {_node(step.otherwise)}')
        core.append('</Fallback>')
    guards = (
        [f'<TimeRemainingAbove seconds="{step.time_above:g}"/>'] if step.time_above > 0.0
        else []) + [_flag_node('FlagIs', state) for state in step.when]
    effects = [_flag_node('SetFlag', state) for state in step.then]
    if guards or effects:
        core = ['<Sequence>', *(f'  {line}' for line in [*guards, *core, *effects]),
                '</Sequence>']
    if len(core) == 1:
        return [f'<ForceSuccess>{core[0]}</ForceSuccess>']
    return ['<ForceSuccess>', *(f'  {line}' for line in core), '</ForceSuccess>']


def render_tree(plan: Plan) -> str:
    """Write the BehaviorTree.CPP v4 tree of a plan."""
    steps = '\n'.join(
        f'            {line}' for step in plan.steps for line in _step_lines(step)
    ) or f'            <AlwaysSuccess name="{EMPTY_TOUR}"/>'
    moved, move = '', ''
    home = '\n'.join(f'      {line}' for line in _home_lines(plan))
    if plan.before_home is not None:
        actuator, position = plan.before_home
        moved = f'\n  First, however the tour ended, {actuator} goes to "{position}".'
        move = f"""      <ForceSuccess>
        <MoveActuator actuator="{actuator}" position="{position}"/>
      </ForceSuccess>
"""
    return f"""<?xml version="1.0"?>
<!--
  Written by {GENERATED_MARK}: the tour plays while more than
  {plan.home_margin:g} s remain, a step that fails being skipped; then back to
  "{plan.home}" (2027 rules, E.3: the robot ends stopped inside the throne room).{moved}
-->
<root BTCPP_format="4" main_tree_to_execute="Main">
  <BehaviorTree ID="Main">
    <Sequence>
      <Fallback name="tour_while_time_remains">
        <ReactiveSequence>
          <TimeRemainingAbove seconds="{plan.home_margin:g}"/>
          <Sequence name="tour">
{steps}
          </Sequence>
        </ReactiveSequence>
        <AlwaysSuccess name="give_up_the_tour"/>
      </Fallback>
{move}{home}
    </Sequence>
  </BehaviorTree>
</root>
"""


@dataclass(frozen=True)
class Timing:
    """When each step would end, and when the robot would be home."""

    step_ends: Tuple[float, ...]
    home_arrival: float
    # Index of the first step still running when the margin forces the return.
    cut_at: Optional[int]
    # Steps whose duration is not counted: sequences written by hand.
    untimed: Tuple[int, ...] = ()
    # Steps that would not play: too little time left, or a flag against them.
    skipped: Tuple[int, ...] = ()


def _plays(step: Step, remaining: float, flags: Mapping[str, bool]) -> bool:
    """Return whether the step's conditions hold; a flag never set is lowered."""
    return remaining > step.time_above and all(
        flags.get(flag, False) == raised for flag, raised in step.when)


def estimate(
    plan: Plan, points: Dict[str, Pose], start: Pose, motion: Motion, duration: float,
    sequences: Optional[Mapping[str, Sequence]] = None,
    actuators: Optional[Mapping[str, ActuatorConfig]] = None,
) -> Timing:
    """
    Optimistic timeline: limits only, no slowdown near targets, no obstacle.

    Every step that plays succeeds at its first try; conditions are judged on
    the time and flags this success leaves.
    """
    sequences, actuators = sequences or {}, actuators or {}
    places = {HOME_DEFAULT: start, **points}
    robot = Robot(start, initial_actuators(actuators))
    clock, ends, untimed, skipped = 0.0, [], [], []
    cut_at: Optional[int] = None
    for index, step in enumerate(plan.steps):
        if not _plays(step, duration - clock, robot.flags):
            skipped.append(index)
        elif step.is_call:
            sequence = sequences.get(step.sequence)
            if sequence is None or sequence.actions is None:
                untimed.append(index)
            else:
                clock += perform(
                    bind(sequence.actions, step.given), robot, places, motion, actuators)
        elif step.is_wait:
            clock += step.seconds
        else:
            target = places.get(step.target)
            if target is None:
                break
            clock += leg_duration(robot.pose, target, motion.under(robot.actuators))
            robot.pose = target
        if index not in skipped:
            robot.flags.update(step.then)
        ends.append(clock)
        if cut_at is None and clock > duration - plan.home_margin:
            cut_at = index
            break
    clock += perform(home_moves(plan), robot, places, motion, actuators)
    way = plan.home_by
    if way is not None and _plays(way, duration - clock, robot.flags):
        sequence = sequences.get(way.sequence)
        if sequence is not None and sequence.actions is not None:
            clock += perform(bind(sequence.actions, way.given), robot, places, motion, actuators)
            return Timing(tuple(ends), clock, cut_at, tuple(untimed), tuple(skipped))
    home = places.get(plan.home, start)
    return Timing(
        tuple(ends), clock + leg_duration(robot.pose, home, motion.under(robot.actuators)),
        cut_at, tuple(untimed),
        tuple(skipped))


def step_route(step: Step, sequences: Optional[Mapping[str, Sequence]] = None) -> List[str]:
    """Places one step drives to, its sequence's included, decisions aside."""
    if step.is_call:
        sequence = (sequences or {}).get(step.sequence)
        if sequence is None or sequence.actions is None:
            return []
        return route(bind(sequence.actions, step.given))
    return [] if step.is_wait else [step.target]


def plan_route(plan: Plan, sequences: Optional[Mapping[str, Sequence]] = None) -> List[str]:
    """Places the plan drives to, sequences included, from the start to home."""
    targets = [HOME_DEFAULT]
    for step in plan.steps:
        targets.extend(step_route(step, sequences))
    if plan.home_by is not None:
        targets.extend(step_route(plan.home_by, sequences))
    return targets + [plan.home]


def plan_carried(
    plan: Plan, sequences: Optional[Mapping[str, Sequence]] = None,
    pumps: Optional[Mapping[str, ActuatorConfig]] = None,
) -> List[bool]:
    """Return, along ``plan_route``, whether each place is reached carrying (ADR-047)."""
    on: Set[str] = set()
    found = [False]
    for step in plan.steps:
        if step.is_call:
            sequence = (sequences or {}).get(step.sequence)
            if sequence is not None and sequence.actions is not None:
                found.extend(carried(bind(sequence.actions, step.given), pumps or {}, on))
        elif not step.is_wait:
            found.append(bool(on))
    carried(home_moves(plan), pumps or {}, on)
    way = plan.home_by
    sequence = None if way is None else (sequences or {}).get(way.sequence)
    if way is not None and sequence is not None and sequence.actions is not None:
        found.extend(carried(bind(sequence.actions, way.given), pumps or {}, set(on)))
    return found + [bool(on)]


def flags_raised(plan: Plan, sequences: Optional[Mapping[str, Sequence]] = None) -> List[str]:
    """Return every flag the plan or a sequence sets, each once, in order."""
    found: List[str] = []
    for step in plan.steps:
        found.extend(flag for flag, _ in step.then)
    for sequence in (sequences or {}).values():
        found.extend(flags_set(sequence.actions or []))
    return list(dict.fromkeys(found))


def _step_problems(
    step: Step, known: Set[str], places: Mapping[str, Pose],
    sequences: Mapping[str, Sequence], walls: Mapping[str, str], roles: Mapping[str, str],
) -> List[str]:
    """Return what is wrong with what one step does, decisions aside."""
    if step.is_call:
        return call_problems(
            sequences.get(step.sequence), step.sequence, step.given, places, walls, roles)
    if step.is_wait and step.seconds < 0.0:
        return ['attente négative']
    if not step.is_wait and step.target not in known:
        return [f'lieu inconnu « {step.target} »']
    return []


def problems(
    plan: Plan, points: Dict[str, Pose],
    sequences: Optional[Mapping[str, Sequence]] = None,
    walls: Optional[Mapping[str, str]] = None,
    roles: Optional[Mapping[str, str]] = None,
    actuators: Optional[Mapping[str, ActuatorConfig]] = None,
) -> List[str]:
    """Plan inconsistencies the engine would reject at startup."""
    sequences, walls, roles = sequences or {}, walls or {}, roles or {}
    known = {HOME_DEFAULT, *points}
    places = {name: Pose(0.0, 0.0, 0.0) for name in known}
    raised = set(flags_raised(plan, sequences))
    found: List[str] = []
    for index, step in enumerate(plan.steps, start=1):
        where = f'étape {index}'
        found.extend(
            f'{where} : {problem}'
            for problem in _step_problems(step, known, places, sequences, walls, roles))
        if step.otherwise is not None:
            found.extend(
                f'{where}, sinon : {problem}' for problem in _step_problems(
                    step.otherwise, known, places, sequences, walls, roles))
            if step.otherwise.decides:
                found.append(f'{where} : l’étape de remplacement ne décide rien')
        if not math.isfinite(step.time_above) or step.time_above < 0.0:
            found.append(f'{where} : temps restant négatif')
        if not 0 <= step.retries <= MAX_RETRIES:
            found.append(f'{where} : entre 0 et {MAX_RETRIES} nouveaux essais')
        if step.retries and step.is_wait:
            found.append(f'{where} : une attente n’est jamais bloquée')
        if not math.isfinite(step.retry_wait) or step.retry_wait < 0.0:
            found.append(f'{where} : attente avant un nouvel essai négative')
        for flag, _ in (*step.when, *step.then):
            if not FLAG_NAME.match(flag):
                found.append(f'{where} : drapeau « {flag} » mal nommé')
        for flag, _ in step.when:
            if FLAG_NAME.match(flag) and flag not in raised:
                found.append(f'{where} : rien ne lève ni ne baisse le drapeau « {flag} »')
    if plan.home not in known:
        found.append(f'retour : lieu inconnu « {plan.home} »')
    if plan.home_otherwise is not None and plan.home_otherwise not in known:
        found.append(f'retour, sinon : lieu inconnu « {plan.home_otherwise} »')
    if plan.home_by is not None:
        found.extend(
            f'retour par une séquence : {problem}' for problem in _step_problems(
                plan.home_by, known, places, sequences, walls, roles))
        for flag, _ in plan.home_by.when:
            if flag not in raised:
                found.append(f'retour par une séquence : rien ne lève ni ne baisse « {flag} »')
    if plan.before_home is not None:
        problem = actuator_problem(*plan.before_home, actuators or {})
        if problem:
            found.append(f'avant le retour : {problem}')
    if not math.isfinite(plan.home_margin) or plan.home_margin < 0.0:
        found.append('la marge de retour doit être positive')
    return found

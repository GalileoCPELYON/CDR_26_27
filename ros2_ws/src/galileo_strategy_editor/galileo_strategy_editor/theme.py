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

from dataclasses import dataclass, field
import math
from typing import Dict, List, Mapping, Optional, Tuple
import xml.etree.ElementTree as ElementTree

from galileo_config.configuration import ActuatorConfig
from galileo_config.geometry import Pose
from galileo_strategy_editor.motion import leg_duration, Motion
from galileo_strategy_editor.sequences import (
    bind,
    call_problems,
    initial_actuators,
    perform,
    Robot,
    route,
    Sequence,
)
import yaml  # type: ignore[import-untyped]


# Written into every generated tree: the editor only rewrites trees it made.
GENERATED_MARK = 'galileo_strategy_editor'
HOME_DEFAULT = 'start'
# Placeholder of a tour without steps: a Sequence needs a child.
EMPTY_TOUR = 'nothing_to_do'


# Attributes of a SubTree call that are not places given to its parameters.
CALL_ATTRIBUTES = frozenset({'ID', 'name', '_autoremap'})


@dataclass(frozen=True)
class Step:
    """One step of the tour: go to a named place, wait, or play a sequence."""

    target: str = ''
    seconds: float = 0.0
    # A sequence of the theme (ADR-031), with the place given to each parameter.
    sequence: str = ''
    places: Tuple[Tuple[str, str], ...] = ()

    @property
    def is_wait(self) -> bool:
        return not self.target and not self.sequence

    @property
    def is_call(self) -> bool:
        return bool(self.sequence)

    @property
    def given(self) -> Dict[str, str]:
        return dict(self.places)

    def label(self) -> str:
        """Say the step in the operator's words."""
        if self.is_call:
            places = ', '.join(place for _, place in self.places)
            return f'{self.sequence} ({places})' if places else self.sequence
        return f'Attendre {self.seconds:g} s' if self.is_wait else f'Aller à {self.target}'


@dataclass
class Plan:
    """
    The tree shape the editor writes (the demo theme's shape).

    The tour runs while more than ``home_margin`` seconds remain, a step that
    fails being skipped (an opponent in the way must not end the tour); then
    the robot drives to ``home`` (rules E.3).
    """

    steps: List[Step] = field(default_factory=list)
    home: str = HOME_DEFAULT
    home_margin: float = 25.0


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


def dump_points(points: Dict[str, Pose], walls: Optional[Dict[str, str]] = None) -> str:
    """Write a points.yaml document, yellow side only, keeping each place's edge."""
    walls = walls or {}
    lines = [
        '# Named places of the theme, yellow side only: galileo_config generates',
        '# blue, and `start` (the start pose of field.yaml) always exists.',
        f'# Written by {GENERATED_MARK}.',
        'schema_version: 2',
        'points:',
    ]
    for name, pose in points.items():
        wall = f', wall: {walls[name]}' if name in walls else ''
        lines.append(
            f'  {name}: {{x: {pose.x:.3f}, y: {pose.y:.3f}, theta: {pose.theta:.4f}{wall}}}',
        )
    return '\n'.join(lines) + '\n'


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
    steps = []
    for wrapper in tour:
        # Each step skips its own failure; trees written before did not.
        node = wrapper[0] if wrapper.tag == 'ForceSuccess' and len(wrapper) == 1 else wrapper
        if node.tag == 'NavigateTo' and node.get('target'):
            steps.append(Step(target=str(node.get('target'))))
        elif node.tag == 'Wait' and node.get('seconds'):
            steps.append(Step(seconds=float(str(node.get('seconds')))))
        elif node.tag == 'SubTree' and node.get('ID') and not len(node):
            steps.append(Step(sequence=str(node.get('ID')), places=tuple(
                (key, value) for key, value in node.attrib.items()
                if key not in CALL_ATTRIBUTES
            )))
        elif node.tag == 'AlwaysSuccess' and node.get('name') == EMPTY_TOUR:
            continue
        else:
            return None
    try:
        home_margin = float(str(margin.get('seconds')))
    except ValueError:
        return None
    return Plan(steps=steps, home=str(home.get('target')), home_margin=home_margin)


def _node(step: Step) -> str:
    if step.is_call:
        given = ''.join(f' {name}="{place}"' for name, place in step.places)
        return f'<SubTree ID="{step.sequence}"{given}/>'
    if step.is_wait:
        return f'<Wait seconds="{step.seconds:g}"/>'
    return f'<NavigateTo target="{step.target}"/>'


def render_tree(plan: Plan) -> str:
    """Write the BehaviorTree.CPP v4 tree of a plan."""
    steps = '\n'.join(
        f'            <ForceSuccess>{_node(step)}</ForceSuccess>' for step in plan.steps
    ) or f'            <AlwaysSuccess name="{EMPTY_TOUR}"/>'
    return f"""<?xml version="1.0"?>
<!--
  Written by {GENERATED_MARK}: the tour plays while more than
  {plan.home_margin:g} s remain, a step that fails being skipped; then back to
  "{plan.home}" (2027 rules, E.3: the robot ends stopped inside the throne room).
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
      <RetryUntilSuccessful num_attempts="3">
        <NavigateTo target="{plan.home}"/>
      </RetryUntilSuccessful>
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


def estimate(
    plan: Plan, points: Dict[str, Pose], start: Pose, motion: Motion, duration: float,
    sequences: Optional[Mapping[str, Sequence]] = None,
    actuators: Optional[Mapping[str, ActuatorConfig]] = None,
) -> Timing:
    """Optimistic timeline: limits only, no slowdown near targets, no obstacle."""
    sequences, actuators = sequences or {}, actuators or {}
    places = {HOME_DEFAULT: start, **points}
    robot = Robot(start, initial_actuators(actuators))
    clock, ends, untimed = 0.0, [], []
    cut_at: Optional[int] = None
    for index, step in enumerate(plan.steps):
        if step.is_call:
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
            clock += leg_duration(robot.pose, target, motion)
            robot.pose = target
        ends.append(clock)
        if cut_at is None and clock > duration - plan.home_margin:
            cut_at = index
            break
    home = places.get(plan.home, start)
    return Timing(
        tuple(ends), clock + leg_duration(robot.pose, home, motion), cut_at, tuple(untimed))


def plan_route(plan: Plan, sequences: Optional[Mapping[str, Sequence]] = None) -> List[str]:
    """Places the plan drives to, sequences included, from the start to home."""
    sequences = sequences or {}
    targets = [HOME_DEFAULT]
    for step in plan.steps:
        if step.is_call:
            sequence = sequences.get(step.sequence)
            if sequence is not None and sequence.actions is not None:
                targets.extend(route(bind(sequence.actions, step.given)))
        elif not step.is_wait:
            targets.append(step.target)
    return targets + [plan.home]


def problems(
    plan: Plan, points: Dict[str, Pose],
    sequences: Optional[Mapping[str, Sequence]] = None,
    walls: Optional[Mapping[str, str]] = None,
) -> List[str]:
    """Plan inconsistencies the engine would reject at startup."""
    sequences, walls = sequences or {}, walls or {}
    known = {HOME_DEFAULT, *points}
    places = {name: Pose(0.0, 0.0, 0.0) for name in known}
    found: List[str] = []
    for index, step in enumerate(plan.steps, start=1):
        if step.is_call:
            found.extend(
                f'étape {index} : {problem}' for problem in call_problems(
                    sequences.get(step.sequence), step.sequence, step.given, places, walls))
        elif step.is_wait and step.seconds < 0.0:
            found.append(f'étape {index} : attente négative')
        elif not step.is_wait and step.target not in known:
            found.append(f'étape {index} : lieu inconnu « {step.target} »')
    if plan.home not in known:
        found.append(f'retour : lieu inconnu « {plan.home} »')
    if not math.isfinite(plan.home_margin) or plan.home_margin < 0.0:
        found.append('la marge de retour doit être positive')
    return found

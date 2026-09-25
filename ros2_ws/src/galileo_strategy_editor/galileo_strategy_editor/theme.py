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
from typing import Dict, List, Optional, Tuple
import xml.etree.ElementTree as ElementTree

from galileo_config.geometry import normalize_angle, Pose
import yaml  # type: ignore[import-untyped]


# Written into every generated tree: the editor only rewrites trees it made.
GENERATED_MARK = 'galileo_strategy_editor'
HOME_DEFAULT = 'start'
# Placeholder of a tour without steps: a Sequence needs a child.
EMPTY_TOUR = 'nothing_to_do'


@dataclass(frozen=True)
class Step:
    """One step of the tour: go to a named place, or wait."""

    target: str = ''
    seconds: float = 0.0

    @property
    def is_wait(self) -> bool:
        return not self.target


@dataclass
class Plan:
    """
    The tree shape the editor writes (the demo theme's shape).

    The tour runs while more than ``home_margin`` seconds remain; then, or as
    soon as a step fails, the robot drives to ``home`` (rules E.3).
    """

    steps: List[Step] = field(default_factory=list)
    home: str = HOME_DEFAULT
    home_margin: float = 25.0


@dataclass(frozen=True)
class Motion:
    """Speed limits the timing estimate assumes."""

    v_max: float
    w_max: float
    linear_accel: float
    angular_accel: float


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
        '# Lieux nommés du thème, côté jaune seulement : galileo_config génère le',
        '# bleu, et `start` (la pose de départ de field.yaml) existe toujours.',
        f'# Écrit par {GENERATED_MARK}.',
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
    for node in tour:
        if node.tag == 'NavigateTo' and node.get('target'):
            steps.append(Step(target=str(node.get('target'))))
        elif node.tag == 'Wait' and node.get('seconds'):
            steps.append(Step(seconds=float(str(node.get('seconds')))))
        elif node.tag == 'AlwaysSuccess' and node.get('name') == EMPTY_TOUR:
            continue
        else:
            return None
    try:
        home_margin = float(str(margin.get('seconds')))
    except ValueError:
        return None
    return Plan(steps=steps, home=str(home.get('target')), home_margin=home_margin)


def render_tree(plan: Plan) -> str:
    """Write the BehaviorTree.CPP v4 tree of a plan."""
    steps = '\n'.join(
        f'            <Wait seconds="{step.seconds:g}"/>' if step.is_wait
        else f'            <NavigateTo target="{step.target}"/>'
        for step in plan.steps
    ) or f'            <AlwaysSuccess name="{EMPTY_TOUR}"/>'
    return f"""<?xml version="1.0"?>
<!--
  Écrit par {GENERATED_MARK} : le tour se joue tant qu'il reste plus de
  {plan.home_margin:g} s, puis, ou dès qu'une étape échoue, retour à « {plan.home} »
  (règlement 2027, E.3 : robot arrêté dans la salle du trône à la fin).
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


def _ramp(distance: float, speed: float, accel: float) -> float:
    """Seconds to cover ``distance`` from rest to rest, trapezoidal profile."""
    distance = abs(distance)
    ramp = speed * speed / accel
    if distance >= ramp:
        return distance / speed + speed / accel
    return 2.0 * math.sqrt(distance / accel)


def leg_duration(start: Pose, target: Pose, motion: Motion) -> float:
    """Turn to face, drive straight, turn to the final heading (ADR-004)."""
    distance = math.hypot(target.x - start.x, target.y - start.y)
    if distance < 1e-6:
        return _ramp(normalize_angle(target.theta - start.theta),
                     motion.w_max, motion.angular_accel)
    heading = math.atan2(target.y - start.y, target.x - start.x)
    return (
        _ramp(normalize_angle(heading - start.theta), motion.w_max, motion.angular_accel)
        + _ramp(distance, motion.v_max, motion.linear_accel)
        + _ramp(normalize_angle(target.theta - heading), motion.w_max, motion.angular_accel)
    )


@dataclass(frozen=True)
class Timing:
    """When each step would end, and when the robot would be home."""

    step_ends: Tuple[float, ...]
    home_arrival: float
    # Index of the first step still running when the margin forces the return.
    cut_at: Optional[int]


def estimate(
    plan: Plan, points: Dict[str, Pose], start: Pose, motion: Motion, duration: float,
) -> Timing:
    """Optimistic timeline: limits only, no slowdown near targets, no obstacle."""
    places = {HOME_DEFAULT: start, **points}
    here, clock, ends = start, 0.0, []
    cut_at: Optional[int] = None
    for index, step in enumerate(plan.steps):
        if step.is_wait:
            clock += step.seconds
        else:
            target = places.get(step.target)
            if target is None:
                break
            clock += leg_duration(here, target, motion)
            here = target
        ends.append(clock)
        if cut_at is None and clock > duration - plan.home_margin:
            cut_at = index
            break
    home = places.get(plan.home, start)
    return Timing(tuple(ends), clock + leg_duration(here, home, motion), cut_at)


def problems(plan: Plan, points: Dict[str, Pose]) -> List[str]:
    """Plan inconsistencies the engine would reject at startup."""
    known = {HOME_DEFAULT, *points}
    found = [
        f'étape {index + 1} : lieu inconnu « {step.target} »'
        for index, step in enumerate(plan.steps)
        if not step.is_wait and step.target not in known
    ]
    if plan.home not in known:
        found.append(f'retour : lieu inconnu « {plan.home} »')
    if not math.isfinite(plan.home_margin) or plan.home_margin < 0.0:
        found.append('la marge de retour doit être positive')
    found.extend(
        f'étape {index + 1} : attente négative'
        for index, step in enumerate(plan.steps) if step.is_wait and step.seconds < 0.0
    )
    return found

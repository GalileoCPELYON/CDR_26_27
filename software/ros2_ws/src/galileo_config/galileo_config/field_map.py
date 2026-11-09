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

"""Immutable initial game layout; never an observation or a navigation permission."""

from __future__ import annotations

from dataclasses import dataclass
import math
from types import MappingProxyType
from typing import Any, List, Mapping, Optional, Sequence, Tuple, Union

from galileo_config.geometry import Pose, reflect_pose

Point = Tuple[float, float]
EPSILON = 1e-9
# A shared quarry's copy on the blue half.
MIRROR_SUFFIX = '_mirror'
# Map roles whose elements hold stones during play (ADR-042). galileo_game
# describes them as a circle or a rectangle, never a polygon.
STONE_HOLDERS = ('quarry', 'tower', 'wall')


@dataclass(frozen=True)
class Rectangle:
    """An oriented rectangle in table coordinates."""

    center: Point
    size: Point
    yaw: float = 0.0

    def outline(self) -> Tuple[Point, ...]:
        """Return its four corners in counterclockwise order."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return tuple(
            (self.center[0] + c * x - s * y, self.center[1] + s * x + c * y)
            for x, y in ((-self.size[0] / 2, -self.size[1] / 2),
                         (self.size[0] / 2, -self.size[1] / 2),
                         (self.size[0] / 2, self.size[1] / 2),
                         (-self.size[0] / 2, self.size[1] / 2))
        )


@dataclass(frozen=True)
class Circle:
    """A circular marking, kept exact rather than tessellated."""

    center: Point
    radius: float


@dataclass(frozen=True)
class Polygon:
    """A simple polygon, with no repeated closing vertex."""

    vertices: Tuple[Point, ...]


Shape = Union[Rectangle, Circle, Polygon]


@dataclass(frozen=True)
class MapSource:
    """Trace a dimension or placement to writing, the plan or an assumption."""

    reference: str
    basis: str
    note: str


@dataclass(frozen=True)
class MapZone:
    """A named painted area, without inferred collision or access semantics."""

    name: str
    role: str
    team: str
    shape: Shape
    source: str


@dataclass(frozen=True)
class InitialObject:
    """One nominal stone before play, never a live world-state fact."""

    name: str
    group: str
    pose: Pose
    # Along its yaw, across it, and up: as it lies.
    size: Tuple[float, float, float]
    source: str
    # Place in its quarry's stack, 0 on the table.
    level: int = 0

    @property
    def base(self) -> float:
        """Return the height of its lower face above the table."""
        return self.level * self.size[2]

    @property
    def footprint(self) -> Rectangle:
        """Return the ground projection of the initial box."""
        return Rectangle((self.pose.x, self.pose.y), self.size[:2], self.pose.theta)


@dataclass(frozen=True)
class FieldMap:
    """Shared immutable geometry expanded into absolute table coordinates."""

    rules_version: str
    sources: Mapping[str, MapSource]
    zones: Tuple[MapZone, ...]
    initial_objects: Tuple[InitialObject, ...]
    object_dimensions_source: str
    # How far a stack may stand from its nominal place before play (ADR-066).
    placement_tolerance: float = 0.0

    @property
    def element_names(self) -> Tuple[str, ...]:
        """
        Return the names a yellow-side theme uses to designate map elements.

        A team zone goes by its seed name (``tower_south``), a quarry by its
        own (``quarry_south_outer``): the same name designates the mirrored
        element for blue, so a theme names elements once, like its places.
        """
        names = []
        for zone in self.zones:
            if zone.team == 'yellow':
                names.append(zone.name.removeprefix('yellow_'))
            elif zone.team == 'neutral' and not zone.name.endswith(MIRROR_SUFFIX):
                names.append(zone.name)
        return tuple(names)

    def element(self, name: str, side: str) -> Optional[MapZone]:
        """Return the zone ``name`` designates for one colour, or None."""
        if name not in self.element_names:
            return None
        zones = {zone.name: zone for zone in self.zones}
        if f'{side}_{name}' in zones:
            return zones[f'{side}_{name}']
        mirrored = name + MIRROR_SUFFIX
        return zones[mirrored] if side == 'blue' and mirrored in zones else zones[name]

    @property
    def stone_groups(self) -> Tuple[Rectangle, ...]:
        """
        Return each quarry's footprint: its stones before play, both halves.

        Moving robots must keep off them; whether a stone has since been taken
        is not known here, so the footprint stays for the whole match.
        """
        return tuple(zone.shape for zone in self.zones
                     if zone.role == 'quarry' and isinstance(zone.shape, Rectangle))

    def element_at(self, point: Point) -> Optional[str]:
        """Return the yellow-side name of the smallest element under a point."""
        found = [(area(zone.shape), name) for name in self.element_names
                 for zone in [self.element(name, 'yellow')]
                 if zone is not None and contains(zone.shape, point)]
        return min(found)[1] if found else None


def area(shape: Shape) -> float:
    """Return the surface of a shape."""
    if isinstance(shape, Circle):
        return math.pi * shape.radius ** 2
    if isinstance(shape, Rectangle):
        return shape.size[0] * shape.size[1]
    points = shape.vertices
    return abs(sum(a[0] * b[1] - b[0] * a[1]
                   for a, b in zip(points, points[1:] + points[:1]))) / 2


def _local(rectangle: Rectangle, point: Point) -> Point:
    """Express a table point in the rectangle's own frame."""
    c, s = math.cos(rectangle.yaw), math.sin(rectangle.yaw)
    dx, dy = point[0] - rectangle.center[0], point[1] - rectangle.center[1]
    return (c * dx + s * dy, -s * dx + c * dy)


# What a robot must drive around: a stone group, or a tower's circle.
Obstacle = Union[Rectangle, Circle]


def point_distance(obstacle: Obstacle, point: Point) -> float:
    """Return how far a point lies from an obstacle, zero inside it."""
    if isinstance(obstacle, Circle):
        return max(0.0, math.dist(point, obstacle.center) - obstacle.radius)
    x, y = _local(obstacle, point)
    return math.hypot(max(abs(x) - obstacle.size[0] / 2, 0.0),
                      max(abs(y) - obstacle.size[1] / 2, 0.0))


def segment_distance(obstacle: Obstacle, start: Point, end: Point) -> float:
    """Return the shortest distance between a segment and an obstacle, zero if they meet."""
    if isinstance(obstacle, Circle):
        return max(0.0, _point_segment(obstacle.center, start, end) - obstacle.radius)
    rectangle = obstacle
    corners = rectangle.outline()
    edges = list(zip(corners, corners[1:] + corners[:1]))
    if (contains(rectangle, start)
            or any(_intersect(start, end, a, b) for a, b in edges)):
        return 0.0
    return min(
        point_distance(rectangle, start), point_distance(rectangle, end),
        *(_point_segment(corner, start, end) for corner in corners))


def _point_segment(point: Point, start: Point, end: Point) -> float:
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = dx * dx + dy * dy
    t = 0.0 if length <= 0.0 else max(0.0, min(1.0, (
        (point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length))
    return math.hypot(point[0] - start[0] - t * dx, point[1] - start[1] - t * dy)


def contains(shape: Shape, point: Point) -> bool:
    """Return whether a table point lies in a shape, its outline included."""
    x, y = point
    if isinstance(shape, Circle):
        return math.hypot(x - shape.center[0], y - shape.center[1]) <= shape.radius + EPSILON
    if isinstance(shape, Rectangle):
        c, s = math.cos(shape.yaw), math.sin(shape.yaw)
        dx, dy = x - shape.center[0], y - shape.center[1]
        return (abs(c * dx + s * dy) <= shape.size[0] / 2 + EPSILON
                and abs(-s * dx + c * dy) <= shape.size[1] / 2 + EPSILON)
    edges = list(zip(shape.vertices, shape.vertices[1:] + shape.vertices[:1]))
    if any(_on_segment(a, b, point) for a, b in edges):
        return True
    inside = False
    for (xa, ya), (xb, yb) in edges:
        if (ya > y) != (yb > y) and x < xa + (y - ya) * (xb - xa) / (yb - ya):
            inside = not inside
    return inside


def reflect(shape: Shape, length: float) -> Shape:
    """Reflect about the table middle, preserving polygon winding."""
    if isinstance(shape, Circle):
        return Circle((length - shape.center[0], shape.center[1]), shape.radius)
    if isinstance(shape, Rectangle):
        pose = reflect_pose(Pose(*shape.center, shape.yaw), length)
        return Rectangle((pose.x, pose.y), shape.size, pose.theta)
    return Polygon(tuple((length - x, y) for x, y in reversed(shape.vertices)))


def _number(value: Any) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError('game_map coordinates and dimensions must be finite')
    return number


def _point(values: Any) -> Point:
    return (_number(values[0]), _number(values[1]))


def _shape(values: Mapping[str, Any]) -> Shape:
    kind = values['type']
    if kind == 'rectangle':
        return Rectangle(_point(values['center']), _point(values['size']),
                         _number(values['yaw']))
    if kind == 'circle':
        return Circle(_point(values['center']), _number(values['radius']))
    return Polygon(tuple(_point(point) for point in values['vertices']))


def _cross(a: Point, b: Point, c: Point) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _on_segment(a: Point, b: Point, p: Point) -> bool:
    return (abs(_cross(a, b, p)) <= EPSILON
            and min(a[0], b[0]) - EPSILON <= p[0] <= max(a[0], b[0]) + EPSILON
            and min(a[1], b[1]) - EPSILON <= p[1] <= max(a[1], b[1]) + EPSILON)


def _intersect(a: Point, b: Point, c: Point, d: Point) -> bool:
    return ((_cross(a, b, c) * _cross(a, b, d) < 0
             and _cross(c, d, a) * _cross(c, d, b) < 0)
            or _on_segment(a, b, c) or _on_segment(a, b, d)
            or _on_segment(c, d, a) or _on_segment(c, d, b))


def _validate_shape(shape: Shape, length: float, width: float, name: str) -> None:
    points: Tuple[Point, ...]
    if isinstance(shape, Circle):
        x, y = shape.center
        r = shape.radius
        points = ((x - r, y - r), (x + r, y + r))
        if r <= 0:
            raise ValueError(f'{name}: radius must be positive')
    else:
        points = shape.outline() if isinstance(shape, Rectangle) else shape.vertices
        if isinstance(shape, Rectangle) and min(shape.size) <= 0:
            raise ValueError(f'{name}: dimensions must be positive')
        if len(set(points)) != len(points):
            raise ValueError(f'{name}: polygon has repeated vertices')
        area = sum(a[0] * b[1] - b[0] * a[1]
                   for a, b in zip(points, points[1:] + points[:1]))
        if abs(area) <= EPSILON:
            raise ValueError(f'{name}: polygon has zero area')
        edges = list(zip(points, points[1:] + points[:1]))
        for i, (a, b) in enumerate(edges):
            for j, (c, d) in enumerate(edges):
                if j <= i + 1 or (i == 0 and j == len(edges) - 1):
                    continue
                if _intersect(a, b, c, d):
                    raise ValueError(f'{name}: polygon intersects itself')
    if any(not (-EPSILON <= x <= length + EPSILON
                and -EPSILON <= y <= width + EPSILON) for x, y in points):
        raise ValueError(f'{name}: shape leaves the table')


def _overlap(a: Rectangle, b: Rectangle) -> bool:
    """Use separating axes; touching box faces do not count as overlap."""
    left, right = a.outline(), b.outline()
    for yaw in (a.yaw, b.yaw):
        for angle in (yaw, yaw + math.pi / 2):
            axis = (math.cos(angle), math.sin(angle))
            lp = [x * axis[0] + y * axis[1] for x, y in left]
            rp = [x * axis[0] + y * axis[1] for x, y in right]
            if min(max(lp), max(rp)) - max(min(lp), min(rp)) <= EPSILON:
                return False
    return True


def load_field_map(
    values: Mapping[str, Any], length: float, width: float, start: Rectangle,
) -> FieldMap:
    """Expand validated YAML and reject invalid geometry or unresolved sources."""
    sources = MappingProxyType({
        name: MapSource(**source) for name, source in values['sources'].items()
    })
    zones = []
    # The existing start_zone remains authoritative: no second set of bounds.
    seeds = [MapZone('start', 'start', 'yellow', start, values['start_source'])]
    seeds.extend(MapZone(name, value['role'], 'yellow', _shape(value['shape']), value['source'])
                 for name, value in values['team_zones'].items())
    for seed in seeds:
        if seed.role in STONE_HOLDERS and isinstance(seed.shape, Polygon):
            raise ValueError(f'{seed.name}: a {seed.role} must be a circle or a rectangle')
        for side in ('yellow', 'blue'):
            zones.append(MapZone(f'{side}_{seed.name}', seed.role, side,
                                 seed.shape if side == 'yellow' else reflect(seed.shape, length),
                                 seed.source))
    stone = values['stone']
    size = tuple(_number(v) for v in stone['size'])
    stone_size = (size[0], size[1], size[2])
    if min(stone_size) <= 0:
        raise ValueError('stone dimensions must be positive')
    count = values['stones_per_quarry']
    objects: List[InitialObject] = []
    for name, quarry in values['quarries'].items():
        center = _point(quarry['center'])
        yaw = _number(quarry['yaw'])
        # The stones lie stacked: the quarry's footprint is one stone's.
        seed_shape = Rectangle(center, (size[0], size[1]), yaw)
        for mirrored in ((False, True) if quarry['mirror_x'] else (False,)):
            if mirrored and abs(center[0] - length / 2) <= EPSILON:
                raise ValueError(f'{name}: a central quarry cannot mirror onto itself')
            ident = name + (MIRROR_SUFFIX if mirrored else '')
            shape = reflect(seed_shape, length) if mirrored else seed_shape
            zones.append(MapZone(ident, 'quarry', 'neutral', shape, quarry['source']))
            pose = Pose(center[0], center[1], yaw)
            if mirrored:
                pose = reflect_pose(pose, length)
            objects.extend(
                InitialObject(f'{ident}_stone_{level + 1}', ident, pose, stone_size,
                              quarry['source'], level)
                for level in range(count))
    identifiers = [zone.name for zone in zones] + [obj.name for obj in objects]
    if len(set(identifiers)) != len(identifiers):
        raise ValueError('game_map IDs must remain unique after symmetry expansion')
    elements: Sequence[Union[MapZone, InitialObject]] = [*zones, *objects]
    for element in elements:
        if element.source not in sources:
            raise ValueError(f'{element.name}: unknown game_map source {element.source!r}')
        shape = element.shape if isinstance(element, MapZone) else element.footprint
        _validate_shape(shape, length, width, element.name)
    for i, first in enumerate(objects):
        for second in objects[i + 1:]:
            # A quarry's stones stand on one another, never on another quarry's.
            if first.group != second.group and _overlap(first.footprint, second.footprint):
                raise ValueError(f'initial stones overlap: {first.name}, {second.name}')
    if stone['source'] not in sources:
        raise ValueError('unknown stone dimensions source')
    tolerance = _number(stone['placement_tolerance'])
    if not tolerance > 0.0:
        raise ValueError('stone placement tolerance must be positive')
    return FieldMap(
        values['rules_version'], sources, tuple(zones), tuple(objects), stone['source'],
        tolerance)

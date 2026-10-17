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

"""Initial layout geometry, evidence, symmetry and consumer-independent drawing."""

from dataclasses import FrozenInstanceError
import math
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET

from galileo_config import installed_config_paths, load_project_config
from galileo_config.field_map import Circle, Polygon, Rectangle, reflect
from galileo_config.field_svg import initial_layout_svg
import pytest
import yaml  # type: ignore[import-untyped]


def config() -> Any:
    """Read the same installed files as the launches and the GUIs."""
    return load_project_config(*installed_config_paths())


def changed(tmp_path: Path, edit: Any) -> Any:
    """Load a user configuration with one deliberately changed constraint."""
    field, robot = installed_config_paths()
    document = yaml.safe_load(Path(field).read_text())
    edit(document)
    path = tmp_path / 'field.yaml'
    path.write_text(yaml.safe_dump(document))
    return load_project_config(str(path), robot)


def test_written_counts_and_dimensions_with_explicit_placement_assumptions() -> None:
    layout = config().field.game_map
    assert len(layout.initial_objects) == 30
    assert len({obj.group for obj in layout.initial_objects}) == 10
    assert all(obj.size == (0.32, 0.11, 0.11) for obj in layout.initial_objects)
    # Three stones lying on one another: 330 mm, just under the LiDAR plane.
    assert max(obj.base + obj.size[2] for obj in layout.initial_objects) == pytest.approx(0.33)
    assert all(layout.sources[obj.source].basis == 'assumption' for obj in layout.initial_objects)
    assert layout.sources[layout.object_dimensions_source].basis == 'written'
    for role, count in [('start', 2), ('courtyard', 2), ('stable', 4),
                        ('wall', 10), ('tower', 8), ('moat', 6), ('quarry', 10)]:
        assert sum(zone.role == role for zone in layout.zones) == count
    for zone in layout.zones:
        if zone.role == 'wall':
            assert zone.shape.size == (0.4, 0.15)
        if zone.role == 'tower':
            assert zone.shape.radius == 0.1


def test_start_bounds_are_shared_instead_of_copied() -> None:
    field = config().field
    for side in ('yellow', 'blue'):
        start = field.start_zone(side)
        zone = next(z for z in field.game_map.zones if z.name == f'{side}_start')
        expected = ((start.x_min, start.y_min), (start.x_max, start.y_min),
                    (start.x_max, start.y_max), (start.x_min, start.y_max))
        for point in expected:
            assert min(math.dist(point, actual) for actual in zone.shape.outline()) < 1e-9


@pytest.mark.parametrize('shape', [
    Rectangle((0.7, 0.6), (0.4, 0.15), 0.3), Circle((0.5, 0.4), 0.1),
    Polygon(((0.0, 0.5), (0.75, 0.8), (0.75, 1.2), (0.0, 1.5))),
])
def test_reflection_is_an_involution_and_keeps_geometry(shape: Any) -> None:
    twice = reflect(reflect(shape, 3.0), 3.0)
    if isinstance(shape, Circle):
        assert isinstance(twice, Circle)
        assert twice.center == pytest.approx(shape.center)
        assert twice.radius == shape.radius
    else:
        assert isinstance(twice, (Rectangle, Polygon))
        points = shape.outline() if isinstance(shape, Rectangle) else shape.vertices
        result = twice.outline() if isinstance(twice, Rectangle) else twice.vertices
        for a, b in zip(points, result):
            assert a == pytest.approx(b)


def test_all_team_zones_and_stone_indices_reflect_once() -> None:
    field = config().field
    zones = {z.name: z for z in field.game_map.zones}
    for name, zone in zones.items():
        if zone.team == 'yellow':
            partner = zones['blue_' + name.removeprefix('yellow_')]
            assert partner.shape == reflect(zone.shape, field.length_x)
            assert partner.source == zone.source
    stones = {s.name: s for s in field.game_map.initial_objects}
    for name, stone in stones.items():
        if '_mirror_' not in name and '_center_' not in name:
            group, index = name.rsplit('_stone_', 1)
            other = stones[group + '_mirror_stone_' + index]
            assert other.pose == field.mirror(stone.pose)


def test_layout_is_immutable() -> None:
    layout = config().field.game_map
    with pytest.raises(TypeError):
        layout.sources['new'] = layout.sources['throne']
    with pytest.raises(FrozenInstanceError):
        layout.zones[0].role = 'obstacle'


@pytest.mark.parametrize('edit', [
    lambda d: d.update(schema_version=2),
    lambda d: d.pop('game_map'),
    lambda d: d['game_map']['team_zones']['wall_front'].update(source='missing'),
    lambda d: d['game_map']['team_zones']['wall_front'].update(blocked=True),
    lambda d: d['game_map']['team_zones']['wall_front']['shape'].update(size=[0, 0.1]),
    lambda d: d['game_map']['team_zones']['wall_front']['shape'].update(center=[math.nan, 1]),
    lambda d: d['game_map']['team_zones']['tower_south']['shape'].update(center=[0, 0]),
    lambda d: d['game_map']['team_zones']['courtyard']['shape'].update(
        vertices=[[0, 0], [0.4, 0.4], [0, 0.4], [0.4, 0]]),
    lambda d: d['game_map']['team_zones']['courtyard']['shape'].update(
        vertices=[[0, 0], [0.4, 0], [0.4, 0.4], [0, 0]]),
    # Legal for the schema, but galileo_game holds no polygonal stone holder.
    lambda d: d['game_map']['team_zones']['wall_front'].update(
        shape={'type': 'polygon', 'vertices': [[1, 1], [1.2, 1], [1.2, 1.1]]}),
    lambda d: d['game_map']['quarries']['quarry_center_south'].update(mirror_x=True),
    lambda d: d['game_map']['quarries']['quarry_south_outer'].update(center=[0.02, 0.055]),
    lambda d: d['game_map']['quarries']['quarry_south_outer'].update(center=[1.25, 0.055]),
    lambda d: d['game_map']['team_zones'].update(start={
        'role': 'stable', 'source': 'painted',
        'shape': {'type': 'circle', 'center': [1, 1], 'radius': 0.1}}),
])
def test_bad_geometry_schema_and_sources_fail_at_load(tmp_path: Path, edit: Any) -> None:
    with pytest.raises(ValueError):
        changed(tmp_path, edit)


def test_svg_uses_metric_coordinates_with_y_up_and_unique_ids() -> None:
    field = config().field
    doc = ET.fromstring(initial_layout_svg(field.game_map, field.length_x, field.width_y))
    ns = {'s': 'http://www.w3.org/2000/svg'}
    assert doc.attrib['viewBox'] == '0 0 3000.0 2000.0'
    ids = [el.attrib['id'] for el in doc.iter() if 'id' in el.attrib]
    assert len(ids) == len(set(ids))
    assert len(doc.findall("s:g[@id='initial_stones']/s:polygon", ns)) == 30
    south = doc.find(".//s:g[@id='yellow_tower_south']/s:circle", ns)
    assert south is not None
    assert float(south.attrib['cx']) == 500
    assert float(south.attrib['cy']) == 1600
    assert float(south.attrib['r']) == 100


def test_a_point_designates_the_smallest_element_under_it() -> None:
    layout = config().field.game_map
    # The throne room lies inside the courtyard: the smaller one wins.
    assert layout.element_at((0.25, 1.0)) == 'start'
    assert layout.element_at((0.1, 1.4)) == 'courtyard'
    assert layout.element_at((0.5, 0.4)) == 'tower_south'
    assert layout.element_at((1.5, 0.45)) == 'quarry_center_south'
    assert layout.element_at((0.75, 0.05)) == 'quarry_south_outer'
    # Blue elements are designated by their yellow names only.
    assert layout.element_at((2.25, 0.05)) is None
    assert layout.element_at((1.5, 1.0)) is None
    assert 'quarry_south_outer_mirror' not in layout.element_names

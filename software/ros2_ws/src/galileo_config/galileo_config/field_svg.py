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

"""Shared diagnostic SVG for the initial layout, independent of Qt and ROS."""

from __future__ import annotations

from xml.etree.ElementTree import Element, SubElement, tostring

from galileo_config.field_map import Circle, FieldMap, Rectangle, Shape


SVG = 'http://www.w3.org/2000/svg'
TEAM_COLOURS = {'yellow': '#ffcb22', 'blue': '#51a7ff', 'neutral': '#ffffff'}


def _element(parent: Element, shape: Shape, width: float) -> Element:
    # SVG has y down. Convert here once; every consumer uses the same viewBox.
    if isinstance(shape, Circle):
        return SubElement(parent, 'circle', {
            'cx': str(shape.center[0] * 1000),
            'cy': str((width - shape.center[1]) * 1000),
            'r': str(shape.radius * 1000),
        })
    points = shape.outline() if isinstance(shape, Rectangle) else shape.vertices
    return SubElement(parent, 'polygon', {
        'points': ' '.join(f'{x * 1000:.6f},{(width - y) * 1000:.6f}' for x, y in points),
    })


def initial_layout_svg(layout: FieldMap, length: float, width: float) -> bytes:
    """Render nominal zones and stones as transparent SVG over the whole table."""
    svg = Element('svg', {
        'xmlns': SVG, 'viewBox': f'0 0 {length * 1000} {width * 1000}',
        'width': str(length * 1000), 'height': str(width * 1000),
    })
    SubElement(svg, 'title').text = 'Implantation initiale — ' + layout.rules_version
    SubElement(svg, 'desc').text = (
        'Zones peintes et positions initiales nominales des pierres. '
        'Ce dessin ne représente ni des obstacles détectés ni des interdictions de passage.'
    )
    zones = SubElement(svg, 'g', {'id': 'zones'})
    for zone in layout.zones:
        # Quarry outlines duplicate the union of nominal stone footprints;
        # individual stones below are the more useful diagnostic view.
        if zone.role == 'quarry':
            continue
        group = SubElement(zones, 'g', {'id': zone.name})
        source = layout.sources[zone.source]
        SubElement(group, 'title').text = f'{zone.name}: {source.reference}; {source.note}'
        halo = _element(group, zone.shape, width)
        halo.attrib.update({'fill': 'none', 'stroke': '#172331', 'stroke-width': '10',
                            'stroke-opacity': '0.8'})
        shape = _element(group, zone.shape, width)
        shape.attrib.update({'fill': TEAM_COLOURS[zone.team], 'fill-opacity': '0.06',
                             'stroke': TEAM_COLOURS[zone.team], 'stroke-width': '4'})
        if zone.role == 'courtyard':
            shape.set('stroke-dasharray', '12 8')
    stones = SubElement(svg, 'g', {'id': 'initial_stones'})
    for stone in layout.initial_objects:
        shape = _element(stones, stone.footprint, width)
        shape.attrib.update({'id': stone.name, 'fill': '#fff1ce', 'fill-opacity': '0.7',
                             'stroke': '#76295d', 'stroke-width': '5',
                             'stroke-dasharray': '10 6'})
        SubElement(shape, 'title').text = stone.name + ': initial nominal placement'
    return tostring(svg, encoding='utf-8', xml_declaration=True)

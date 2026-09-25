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


"""Every theme is complete: its tree and sequences only name places its points define."""

from pathlib import Path
import xml.etree.ElementTree as ElementTree

from galileo_config import installed_config_paths, load_project_config
import pytest

THEMES = Path(__file__).resolve().parent.parent / 'themes'


@pytest.mark.parametrize('theme', sorted(path.name for path in THEMES.iterdir()))
def test_every_named_place_exists_and_fits_on_the_table(theme: str) -> None:
    config = load_project_config(*installed_config_paths())
    # Loading mirrors blue and rejects any place the robot could not turn at.
    values = config.strategy_parameters(str(THEMES / theme / 'points.yaml'))
    names = values['points.names']
    walled = {name for name, wall in zip(names, values['points.yellow.wall']) if wall >= 0}
    files = [THEMES / theme / 'tree.xml', *sorted((THEMES / theme).glob('sequences/*.xml'))]
    trees = [ElementTree.parse(file) for file in files]
    # A sequence's parameters, written {name}, get their place from its
    # caller: the literal places, in a NavigateTo or a SubTree call, must exist.
    targets = {
        value for tree in trees for node in tree.iter()
        for key, value in node.attrib.items()
        if (node.tag, key) in (('NavigateTo', 'target'), ('Recalibrate', 'target'))
        or (node.tag == 'SubTree' and key not in ('ID', 'name', '_autoremap'))
    }
    literal = {target for target in targets if not target.startswith('{')}
    assert literal, f'{theme} never moves'
    assert literal <= set(names), f'{theme} names unknown places {literal - set(names)}'
    recalibrations = {
        node.get('target') for tree in trees for node in tree.iter('Recalibrate')
        if not str(node.get('target')).startswith('{')
    }
    assert recalibrations <= walled, f'{theme} recalibrates from {recalibrations - walled}'

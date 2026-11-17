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
    # Without a target, the robot docks the nearest edge it can (ADR-055).
    recalibrations = {
        node.get('target') for tree in trees for node in tree.iter('Recalibrate')
        if node.get('target') and not str(node.get('target')).startswith('{')
    }
    assert recalibrations <= walled, f'{theme} recalibrates from {recalibrations - walled}'


@pytest.mark.parametrize('theme', sorted(path.name for path in THEMES.iterdir()))
def test_every_actuator_move_is_one_robot_yaml_describes(theme: str) -> None:
    # An actuator, or a group of them such as a gripper row (ADR-068).
    actuators = load_project_config(*installed_config_paths()).robot.commandable_actuators
    files = [THEMES / theme / 'tree.xml', *sorted((THEMES / theme).glob('sequences/*.xml'))]
    moves = {
        (node.get('actuator'), node.get('position'))
        for file in files for node in ElementTree.parse(file).iter('MoveActuator')
    }
    unknown = {
        (actuator, position) for actuator, position in moves
        if actuator not in actuators or position not in actuators[actuator].positions
    }
    assert not unknown, f'{theme} moves {unknown}, which robot.yaml does not describe'


@pytest.mark.parametrize('theme', sorted(path.name for path in THEMES.iterdir()))
def test_every_pace_is_one_robot_yaml_describes(theme: str) -> None:
    paces = load_project_config(*installed_config_paths()).robot.paces
    files = [THEMES / theme / 'tree.xml', *sorted((THEMES / theme).glob('sequences/*.xml'))]
    named = {
        node.get('pace') for file in files for node in ElementTree.parse(file).iter()
        if node.tag in ('NavigateTo', 'Translate', 'Rotate') and node.get('pace')
    }
    assert named <= set(paces), f'{theme} names paces {named - set(paces)} robot.yaml lacks'


@pytest.mark.parametrize('theme', sorted(path.name for path in THEMES.iterdir()))
def test_every_flag_read_is_one_something_sets(theme: str) -> None:
    # The engine refuses the theme otherwise (ADR-036); say so before a build.
    files = [THEMES / theme / 'tree.xml', *sorted((THEMES / theme).glob('sequences/*.xml'))]
    nodes = [node for file in files for node in ElementTree.parse(file).iter()]
    written = {node.get('flag') for node in nodes if node.tag == 'SetFlag'}
    read = {node.get('flag') for node in nodes if node.tag == 'FlagIs'}
    assert read <= written, f'{theme} reads flags nothing sets: {read - written}'

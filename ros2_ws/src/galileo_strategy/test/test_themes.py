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


"""Every theme is complete: its tree only names places its points define."""

from pathlib import Path
import xml.etree.ElementTree as ElementTree

from galileo_config import installed_config_paths, load_project_config
import pytest

THEMES = Path(__file__).resolve().parent.parent / 'themes'


@pytest.mark.parametrize('theme', sorted(path.name for path in THEMES.iterdir()))
def test_every_named_place_exists_and_fits_on_the_table(theme: str) -> None:
    config = load_project_config(*installed_config_paths())
    # Loading mirrors blue and rejects any place the robot could not turn at.
    names = config.strategy_parameters(str(THEMES / theme / 'points.yaml'))['points.names']
    tree = ElementTree.parse(THEMES / theme / 'tree.xml')
    targets = {node.get('target') for node in tree.iter('NavigateTo')}
    assert targets, f'{theme} never moves'
    assert targets <= set(names), f'{theme} names unknown places {targets - set(names)}'

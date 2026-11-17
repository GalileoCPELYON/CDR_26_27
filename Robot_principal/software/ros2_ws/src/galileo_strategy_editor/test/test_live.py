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

"""What the editor starts beside Gazebo, without a simulation."""

from pathlib import Path
import time

from galileo_config import installed_config_paths, load_project_config
from galileo_config.geometry import Pose
from galileo_strategy_editor.live import (
    _Process,
    gazebo_command,
    strategy_command,
    strategy_parameters,
)
from galileo_strategy_editor.theme import dump_points, Plan, render_tree


def test_the_engine_plays_the_saved_source_themes(tmp_path: Path) -> None:
    for name in ('alpha', 'beta'):
        folder = tmp_path / name
        folder.mkdir()
        (folder / 'points.yaml').write_text(
            dump_points({'tour_a': Pose(0.9, 1.4, 0.0)}), encoding='utf-8')
        (folder / 'tree.xml').write_text(render_tree(Plan()), encoding='utf-8')
    # A theme never saved has no tree: the engine is not offered it.
    (tmp_path / 'draft').mkdir()
    config = load_project_config(*installed_config_paths())
    values = strategy_parameters(config, tmp_path, 'beta')
    assert values['themes.names'] == ['alpha', 'beta'] and values['theme'] == 'beta'
    assert values['themes.alpha.tree_file'] == str(tmp_path / 'alpha' / 'tree.xml')
    assert 'actuators.names' in values and 'paces.names' in values
    command = strategy_command('/tmp/parameters.yaml')
    assert command[0].endswith('lib/galileo_strategy/strategy')
    assert command[-2:] == ['-p', 'use_sim_time:=true']
    assert '/tmp/parameters.yaml' in command
    # Gazebo leaves the engine to the editor.
    assert 'strategy:=false' in gazebo_command('beta')
    assert 'strategy_theme:=beta' in gazebo_command('beta')
    # The robot of the CAD carries no Graal (ADR-067): none on the table.
    assert not any(argument.startswith('grail:=') for argument in gazebo_command('beta'))


def test_a_child_deaf_to_ctrl_c_is_stopped_anyway() -> None:
    process = _Process('test')
    process.start(['sh', '-c', 'trap "" INT; sleep 30'])
    assert process.running
    started = time.monotonic()
    process.stop(timeout=0.6)
    assert not process.running
    assert time.monotonic() - started < 5.0

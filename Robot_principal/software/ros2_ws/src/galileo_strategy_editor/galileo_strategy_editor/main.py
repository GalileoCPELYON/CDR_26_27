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

"""Run the strategy editor on the source themes of galileo_strategy."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Optional

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from galileo_config import installed_config_paths, load_project_config, ProjectConfig
from galileo_strategy_editor.editor_window import EditorWindow
from galileo_strategy_editor.live import Live
from galileo_strategy_editor.style import apply_style
from galileo_strategy_editor.theme import Motion
from python_qt_binding.QtWidgets import QApplication


# The editor writes sources, never the installed copy: a rebuild publishes them.
THEMES_RELATIVE = ('software/ros2_ws/src/galileo_strategy/themes', 'src/galileo_strategy/themes')


def find_themes(start: Path) -> Optional[Path]:
    """Find the source themes folder from the current directory upwards."""
    for folder in (start, *start.parents):
        for relative in THEMES_RELATIVE:
            if (folder / relative).is_dir():
                return folder / relative
    return None


def load_motion(config: ProjectConfig) -> Motion:
    """Read the speed limits of the motor board's profile (robot.yaml, ADR-057)."""
    profile = config.robot.motion
    return Motion(
        v_max=profile['v_max'], w_max=profile['w_max'],
        linear_accel=profile['linear_accel_max'],
        angular_accel=profile['angular_accel_max'],
    )


def table_image() -> str:
    """Return the simulated table picture, or nothing: the table is then drawn."""
    try:
        share = get_package_share_directory('galileo_simulation')
    except PackageNotFoundError:
        return ''
    return str(Path(share, 'media', 'table_2027.jpg'))


def main() -> None:
    """Open the editor window."""
    parser = argparse.ArgumentParser(description='Éditeur de thèmes de galileo_strategy')
    parser.add_argument('--themes', type=Path, help='dossier themes/ à éditer')
    parser.add_argument(
        '--sim', action='store_true',
        help='lancer Gazebo à côté : chaque enregistrement relance la stratégie dans la sim')
    parser.add_argument(
        '--no-ros', action='store_true', help='éditer seulement, sans panneau de simulation')
    arguments, qt_arguments = parser.parse_known_args()
    themes = arguments.themes or find_themes(Path.cwd())
    if themes is None:
        parser.error('dossier themes/ introuvable : lancer depuis le dépôt ou passer --themes')
    app = QApplication([sys.argv[0], *qt_arguments])
    apply_style(app)
    config = load_project_config(*installed_config_paths())
    simulation = None if arguments.no_ros else Live(config, themes)
    window = EditorWindow(config, load_motion(config), themes, table_image(), simulation)
    if simulation is not None and arguments.sim:
        simulation.launch_gazebo(window.theme_box.currentText())
    window.show()
    run = getattr(app, 'exec', None) or getattr(app, 'exec_')
    code = run()
    if simulation is not None:
        # Gazebo and the engine the editor started stop with it.
        simulation.close()
    sys.exit(code)


if __name__ == '__main__':
    main()

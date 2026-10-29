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

"""Validate a staged theme with the same C++ engine used by the robot."""

from pathlib import Path
import shutil
import subprocess
import tempfile
from typing import Mapping, Optional, Set

from ament_index_python.packages import get_package_prefix
from galileo_config.configuration import ProjectConfig
from galileo_strategy_editor.sequences import file_name, render_sequence, Sequence
import yaml  # type: ignore[import-untyped]


def validate_theme(
    config: ProjectConfig, source: Path, points: str, tree: Optional[str],
    sequences: Mapping[str, Sequence], removed_files: Set[str],
) -> Optional[str]:
    """Return an engine error without changing the source or editor state."""
    try:
        with tempfile.TemporaryDirectory(prefix='galileo_theme_') as temporary:
            folder = Path(temporary) / 'theme'
            if source.is_dir():
                shutil.copytree(source, folder)
            else:
                folder.mkdir()
            (folder / 'points.yaml').write_text(points, encoding='utf-8')
            if tree is not None:
                (folder / 'tree.xml').write_text(tree, encoding='utf-8')
            sequence_dir = folder / 'sequences'
            for removed in removed_files:
                (sequence_dir / removed).unlink(missing_ok=True)
            for sequence in sequences.values():
                if sequence.editable:
                    sequence_dir.mkdir(exist_ok=True)
                    (sequence_dir / (sequence.file or file_name(sequence.name))).write_text(
                        render_sequence(sequence), encoding='utf-8')
            parameters = {
                'themes.names': ['candidate'], 'theme': 'candidate',
                'themes.candidate.tree_file': str(folder / 'tree.xml'),
                **{f'themes.candidate.{key}': value for key, value in
                   config.strategy_parameters(str(folder / 'points.yaml')).items()},
                **config.actuator_parameters(),
                **config.pace_parameters(),
            }
            files = sorted(str(path) for path in sequence_dir.glob('*.xml'))
            if files:
                parameters['themes.candidate.sequence_files'] = files
            path = Path(temporary) / 'parameters.yaml'
            path.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}),
                            encoding='utf-8')
            executable = (Path(get_package_prefix('galileo_strategy'))
                          / 'lib/galileo_strategy/strategy')
            result = subprocess.run(
                [str(executable), '--validate-only', '--ros-args', '--params-file', str(path)],
                capture_output=True, text=True, timeout=10.0, check=False,
            )
            if result.returncode:
                detail = (result.stderr or result.stdout).strip().replace(str(folder), source.name)
                return 'Moteur de stratégie : ' + (detail or 'validation refusée')
    except (OSError, ValueError, LookupError, subprocess.TimeoutExpired) as error:
        return f'Validation du moteur indisponible : {error}'
    return None

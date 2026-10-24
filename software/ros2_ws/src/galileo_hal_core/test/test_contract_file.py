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

"""hal_contract.yaml and galileo_config together configure the whole contract."""

from pathlib import Path
from typing import Any, Dict

from galileo_config import installed_config_paths, load_project_config
from galileo_hal_core.configuration import FLOAT_PARAMETERS, load_configuration
import pytest
import yaml  # type: ignore[import-untyped]

CONTRACT = Path(__file__).resolve().parents[1] / 'config' / 'hal_contract.yaml'


def _flattened(tree: Dict[str, Any], prefix: str = '') -> Dict[str, Any]:
    values: Dict[str, Any] = {}
    for key, value in tree.items():
        if isinstance(value, dict):
            values.update(_flattened(value, f'{prefix}{key}.'))
        else:
            values[f'{prefix}{key}'] = value
    return values


def _contract() -> Dict[str, Any]:
    return _flattened(
        yaml.safe_load(CONTRACT.read_text(encoding='utf-8'))['/**']['ros__parameters'],
    )


def test_the_contract_file_and_the_project_config_leave_no_parameter_unset() -> None:
    contract = _contract()
    project = load_project_config(*installed_config_paths()).hal_parameters('yellow')
    # Each value has one owner: the contract's timings here, the rest in
    # galileo_config, but the start envelope, which only whoever placed the
    # robot can vouch for (ADR-029).
    assert not set(contract) & set(project)
    placed = {'start_pose.position_bound': 0.01, 'start_pose.heading_bound': 0.01}
    values = {**contract, **project, **placed}
    assert set(FLOAT_PARAMETERS) <= set(values)
    config = load_configuration(values.get)
    assert config.command_timeout == contract['command_timeout']
    assert config.goto_timeout == contract['timeout.go_to_pose']
    # The head slide that decides between the loaded and the reaching footprint.
    assert config.reach is not None and config.reach.actuator == 'head_x'
    assert config.reach.threshold == pytest.approx(0.06)
    assert config.reach.footprint.contains(config.loaded_footprint)
    assert config.vacuums[-1] == 'head_vacuum' and len(config.vacuums) == 5


def test_a_public_pose_published_slower_than_it_goes_stale_is_refused() -> None:
    """Between two samples every subscriber would read the pose as stale."""
    project = load_project_config(*installed_config_paths()).hal_parameters('yellow')
    placed = {'start_pose.position_bound': 0.01, 'start_pose.heading_bound': 0.01}
    values = {**_contract(), **project, **placed}
    values['publication.period'] = values['safety.odom_stale_timeout']
    with pytest.raises(ValueError, match='publication.period'):
        load_configuration(values.get)


def _values() -> Dict[str, Any]:
    project = load_project_config(*installed_config_paths()).hal_parameters('yellow')
    placed = {'start_pose.position_bound': 0.01, 'start_pose.heading_bound': 0.01}
    return {**_contract(), **project, **placed}


def test_a_reach_threshold_that_is_not_positive_is_refused() -> None:
    values = _values()
    values['load.reach_threshold'] = 0.0
    with pytest.raises(ValueError, match='load.reach_threshold'):
        load_configuration(values.get)


def test_a_reaching_footprint_inside_the_loaded_one_is_refused() -> None:
    values = _values()
    values['footprint.reaching.x'] = values['footprint.empty.x']
    values['footprint.reaching.y'] = values['footprint.empty.y']
    with pytest.raises(ValueError, match='reaching footprint'):
        load_configuration(values.get)


def test_a_robot_without_a_head_needs_no_reaching_footprint() -> None:
    values = _values()
    for name in ('load.reach', 'footprint.reaching.x', 'footprint.reaching.y'):
        del values[name]
    assert load_configuration(values.get).reach is None

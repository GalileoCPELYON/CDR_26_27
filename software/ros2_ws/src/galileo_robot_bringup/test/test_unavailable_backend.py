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

"""Verify that unavailable hardware never produces a partial launch."""

from pathlib import Path
import runpy
from typing import Callable, cast, Dict

import pytest


def test_robot_bringup_fails_with_an_explicit_reason() -> None:
    """Reject startup before creating any launch action or hardware stub."""
    launch_path = Path(__file__).parents[1] / 'launch' / 'robot.launch.py'
    namespace: Dict[str, object] = runpy.run_path(str(launch_path))
    generate = cast(
        Callable[[], object],
        namespace['generate_launch_description'],
    )
    assert callable(generate)

    with pytest.raises(RuntimeError, match='CAN backend'):
        generate()

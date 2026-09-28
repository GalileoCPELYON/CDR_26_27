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

"""Simulated actuator board: where each mechanism is, for the HAL and for Gazebo."""

from __future__ import annotations

import math
from typing import Dict, Mapping, Optional, Tuple

from galileo_config.configuration import ActuatorConfig
from galileo_hal_core.actuators import Mechanisms


class SimulatedMechanisms(Mechanisms):
    """
    Every actuator of robot.yaml, with the mechanism the simulation stands for.

    ``values`` is where each mechanism is; ``commands`` what it was told. Each
    moves toward its command at its configured speed. ``jams`` stands for an
    obstruction occupying the open interval (low, high): the mechanism cannot
    enter it.
    """

    def __init__(self, actuators: Mapping[str, ActuatorConfig]) -> None:
        self._configs = dict(actuators)
        self.values: Dict[str, float] = {
            name: config.positions[config.initial] for name, config in self._configs.items()
        }
        self.commands = dict(self.values)
        self.jams: Dict[str, Tuple[float, float]] = {}
        self._last_update: Optional[float] = None

    def command(self, actuator: str, target: float) -> None:
        """Send the mechanism toward ``target``."""
        self.commands[actuator] = target

    def measure(self, actuator: str) -> float:
        """Return where the mechanism is."""
        return self.values[actuator]

    def update(self, now: float) -> None:
        """Let the mechanisms move for the time elapsed since the last update."""
        if self._last_update is not None:
            self.advance(now - self._last_update)
        self._last_update = now

    def advance(self, elapsed: float) -> None:
        """Move each mechanism toward its command, at its speed, up to a jam."""
        for name, config in self._configs.items():
            value, command = self.values[name], self.commands[name]
            step = min(abs(command - value), config.speed * elapsed)
            moved = value + math.copysign(step, command - value)
            if name in self.jams:
                low, high = self.jams[name]
                if value >= high > moved:
                    moved = high
                elif value <= low < moved:
                    moved = low
            self.values[name] = moved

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

"""Simulated actuator board: MoveActuator of galileo_hal_core, in state only."""

from galileo_hal_core.actuator_node import ActuatorNode
from galileo_hal_core.runtime import spin
from galileo_hal_sim.mechanisms import SimulatedMechanisms


def main() -> None:
    """Serve the simulated actuators."""
    spin(lambda: ActuatorNode('sim_actuators', SimulatedMechanisms))


if __name__ == '__main__':
    main()

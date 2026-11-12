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

"""Robot actuators: MoveActuator of galileo_hal_core over the actuator board on CAN (ADR-069)."""

from __future__ import annotations

from typing import Any, Callable, Mapping, Optional

from galileo_can_catalog import Catalog, load_catalog
from galileo_config.configuration import ActuatorConfig
from galileo_hal_can.actuator_board import ActuatorBoard, NODE
from galileo_hal_can.backend import board_frames
from galileo_hal_can.configuration import (
    declare_link_parameters, LinkSettings, load_link_settings,
)
from galileo_hal_can.mechanisms import CanMechanisms
from galileo_hal_can.transport import open_bus, Transport
from galileo_hal_core.actuator_node import ActuatorNode
from galileo_hal_core.runtime import spin


TransportFactory = Callable[[LinkSettings, Catalog], Transport]


def bus(settings: LinkSettings, catalog: Catalog) -> Transport:
    """
    Open the bus ``can.channel`` names, receiving only what the actuator board sends.

    ``sim:<bus>`` is the board's simulated bus in Gazebo (ADR-070), else SocketCAN.
    """
    return open_bus(settings.channel, board_frames(catalog, NODE))


class CanActuatorNode(ActuatorNode):
    """
    The actuators of robot.yaml on the actuator board, behind the HAL's permission.

    Like the HAL over the motor board (ADR-049), the node refuses to start if
    the board does not answer or runs another catalogue.
    """

    def __init__(self, transport: TransportFactory = bus) -> None:
        self._transport_factory = transport
        self._transport: Optional[Transport] = None
        super().__init__('can_actuators', self._attach)

    def _attach(self, actuators: Mapping[str, ActuatorConfig]) -> CanMechanisms:
        # Called by ActuatorNode once its own parameters are declared.
        declare_link_parameters(self)
        settings = load_link_settings(lambda name: self.get_parameter(name).value)
        catalog = load_catalog()
        self._transport = self._transport_factory(settings, catalog)
        board = ActuatorBoard(catalog, self._transport)
        self._transport.start(board.on_frame)
        identity = board.open_link(settings.link_timeout, settings.reply_timeout)
        self.get_logger().info(
            f'Actuator board on {settings.channel}: boot 0x{identity.boot_id:04X}, '
            f'catalogue 0x{identity.fingerprint:08X}, build 0x{identity.firmware_build:08X}')
        value: Callable[[str], Any] = lambda name: self.get_parameter(name).value  # noqa: E731
        return CanMechanisms(
            actuators, board,
            lift=str(value('gripper.lift')),
            plate=str(value('gripper.plate')),
            circuits=tuple(value('load.vacuums') or ()),
            heartbeat_timeout=settings.heartbeat_timeout,
        )

    def destroy_node(self) -> None:
        """Release the bus with the node."""
        if self._transport is not None:
            self._transport.close()
            self._transport = None
        super().destroy_node()


def main() -> None:
    """Serve the actuators over the CAN bus."""
    spin(CanActuatorNode)


if __name__ == '__main__':
    main()

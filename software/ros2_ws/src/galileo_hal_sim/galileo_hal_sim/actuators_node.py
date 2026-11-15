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

"""
Emulated actuator board: MoveActuator of galileo_hal_core, and its outputs.

Gazebo's actuator board with firmware:=false (ADR-075): it carries every
actuator of robot.yaml, the drawer included, while the board's firmware
(galileo_sim_actuators, ADR-070) has no frame for the drawer yet.
"""

from typing import Any, Dict, List, Mapping, Tuple

from galileo_config.configuration import ActuatorConfig
from galileo_hal_core.actuator_node import ActuatorNode
from galileo_hal_core.runtime import spin
from galileo_hal_sim.mechanisms import SimulatedMechanisms
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


# The board's outputs, at the control rate of galileo_hal_core.
OUTPUT_PERIOD = 0.02


class Outputs:
    """Which outputs Gazebo still has to hear: each message costs every subscriber."""

    def __init__(self) -> None:
        self._sent: Dict[str, Tuple[float, int]] = {}

    def due(self, name: str, value: float, subscribers: int) -> bool:
        """Return whether ``value`` goes out: it changed, or a new subscriber may lack it."""
        if self._sent.get(name) == (value, subscribers):
            return False
        self._sent[name] = (value, subscribers)
        return True


def drive_outputs(node: Node, board: SimulatedMechanisms) -> None:
    """
    Publish where each mechanism is on sim/actuators/<name>, for Gazebo.

    The simulated world follows the board as real mechanisms follow their
    drivers: the lift joint its position, a suction row its pump. Gazebo
    alone decides what the cups then hold.
    """
    publishers = {
        name: node.create_publisher(
            Float64, f'sim/actuators/{name}',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        for name in board.values
    }

    outputs = Outputs()

    def publish() -> None:
        for name, publisher in publishers.items():
            value = board.values[name]
            # Gazebo holds the last command; a volatile subscriber that
            # matched since gets it again.
            if outputs.due(name, value, publisher.get_subscription_count()):
                publisher.publish(Float64(data=value))

    node.create_timer(OUTPUT_PERIOD, publish, clock=Clock(clock_type=ClockType.STEADY_TIME))


def measure_joints(node: Node, board: SimulatedMechanisms) -> None:
    """Measure the actuators whose joints Gazebo reports on sim/joint_states."""
    actuators: Any = node.declare_parameter(
        'joints.actuators', Parameter.Type.STRING_ARRAY).value or []
    names: Any = node.declare_parameter('joints.names', Parameter.Type.STRING_ARRAY).value or []
    if len(actuators) != len(names):
        raise ValueError('joints.actuators and joints.names must pair up')
    board.follow_joints(dict(zip(actuators, names)))

    def observed(message: JointState) -> None:
        for name, position in zip(message.name, message.position):
            board.observe(name, position)

    node.create_subscription(JointState, 'sim/joint_states', observed, 10)


def main() -> None:
    """Serve the simulated actuators and drive their mechanisms in Gazebo."""
    boards: List[SimulatedMechanisms] = []

    def board(actuators: Mapping[str, ActuatorConfig]) -> SimulatedMechanisms:
        boards.append(SimulatedMechanisms(actuators))
        return boards[-1]

    def node() -> ActuatorNode:
        served = ActuatorNode('sim_actuators', board)
        drive_outputs(served, boards[-1])
        measure_joints(served, boards[-1])
        return served

    spin(node)


if __name__ == '__main__':
    main()

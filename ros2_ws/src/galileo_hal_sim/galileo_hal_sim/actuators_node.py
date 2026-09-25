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

"""Simulated actuator board: MoveActuator served on the HAL's own permission."""

from __future__ import annotations

import time
from typing import Any, Dict, Optional, Tuple

from galileo_config.configuration import ActuatorConfig
from galileo_hal_sim.actuators import ActuatorBank, Code, Ending
from galileo_interfaces.action import MoveActuator
from galileo_interfaces.msg import ActuatorState, ActuatorStates, HalStatus
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future


# The HAL publishes its status every 0.1 s: a silent HAL grants nothing.
STATUS_MAX_AGE = 0.5
CONTROL_PERIOD = 0.02
FEEDBACK_PERIOD = 0.1


class SimActuators(Node):
    """
    Move the actuators of robot.yaml, in state only: nothing is drawn in Gazebo.

    Moving needs the permission the HAL grants the drive, read from its own
    status: refused armed, after the match and under emergency stop, and
    interrupted when it falls (ADR-029, ADR-033). No lease: an actuator moves
    while the robot drives.
    """

    def __init__(self) -> None:
        super().__init__('sim_actuators')
        self._bank = ActuatorBank(self._load_actuators())
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._status: Optional[HalStatus] = None
        self._status_received = -1.0
        self._last_step = time.monotonic()
        self._last_feedback = 0.0
        # Moves in flight: the goal waiting on each, and its verdict to come.
        self._pending: Dict[int, Tuple[Any, Future[Ending]]] = {}
        self.create_subscription(
            HalStatus, 'hal/status', self._on_status,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        # Every actuator at the feedback rate: the screen shows it live.
        self._state_pub = self.create_publisher(
            ActuatorStates, 'actuators/state',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self._server = ActionServer(
            self, MoveActuator, 'actuators/move',
            execute_callback=self._execute,
            # Accepted to be answered: a refusal carries its reason in the result.
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
        )
        self.create_timer(CONTROL_PERIOD, self._step, clock=self._steady)
        self.get_logger().info(
            f'Simulated actuators: {", ".join(self._bank.names) or "none"}',
        )

    def _load_actuators(self) -> Dict[str, ActuatorConfig]:
        # Typed without defaults: an actuator galileo_config did not describe
        # in full is a launch error, not an actuator moving on made-up values.
        names: Any = self.declare_parameter('actuators.names', Parameter.Type.STRING_ARRAY).value
        actuators = {}
        for name in names or ():
            prefix = f'actuators.{name}.'
            values: Dict[str, Any] = {
                key: self.declare_parameter(prefix + key, kind).value
                for key, kind in (
                    ('feedback', Parameter.Type.BOOL),
                    ('minimum', Parameter.Type.DOUBLE),
                    ('maximum', Parameter.Type.DOUBLE),
                    ('speed', Parameter.Type.DOUBLE),
                    ('tolerance', Parameter.Type.DOUBLE),
                    ('initial', Parameter.Type.STRING),
                    ('position_names', Parameter.Type.STRING_ARRAY),
                    ('position_values', Parameter.Type.DOUBLE_ARRAY),
                )
            }
            missing = [key for key, value in values.items() if value is None]
            if missing or len(values['position_names']) != len(values['position_values']):
                raise ValueError(f'{prefix}* is incomplete ({missing}): use galileo_config')
            actuators[name] = ActuatorConfig(
                feedback=values['feedback'],
                minimum=values['minimum'],
                maximum=values['maximum'],
                speed=values['speed'],
                tolerance=values['tolerance'],
                initial=values['initial'],
                positions=dict(zip(values['position_names'], values['position_values'])),
            )
        return actuators

    def _on_status(self, message: HalStatus) -> None:
        self._status = message
        self._status_received = time.monotonic()

    def _refusal(self, now: float) -> str:
        """Return why nothing may move now, or an empty string."""
        if self._status is None or now - self._status_received > STATUS_MAX_AGE:
            return 'no fresh HAL status: permission unknown'
        if not self._status.motion_permitted:
            return f'motion not permitted: {self._status.detail}'
        return ''

    async def _execute(self, goal_handle: Any) -> MoveActuator.Result:
        request = goal_handle.request
        result = MoveActuator.Result()
        refusal = self._refusal(time.monotonic())
        target, what = self._bank.resolve(request.actuator, request.position, request.value)
        if not refusal and target is None:
            refusal = what
        if refusal:
            goal_handle.abort()
            result.code, result.detail = Code.REFUSED, refusal
            return result
        assert target is not None
        move, replaced = self._bank.start(request.actuator, target, time.monotonic())
        if replaced is not None:
            self._conclude(replaced)
        verdict: Future[Ending] = Future()
        self._pending[move.ident] = (goal_handle, verdict)
        self.get_logger().info(f'{request.actuator} -> {what}')
        ending = await verdict
        assert ending is not None
        if ending.code in (Code.REACHED, Code.COMMANDED):
            goal_handle.succeed()
        elif ending.code is Code.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        result.code, result.detail, result.value = int(ending.code), ending.detail, ending.value
        return result

    def _step(self) -> None:
        now = time.monotonic()
        self._bank.advance(now - self._last_step)
        self._last_step = now
        for ident, (goal_handle, _) in list(self._pending.items()):
            if goal_handle.is_cancel_requested:
                ending = self._bank.cancel(ident)
                if ending is not None:
                    self._conclude(ending)
        refusal = self._refusal(now)
        endings = self._bank.interrupt(refusal) if refusal else self._bank.settle(now)
        for ending in endings:
            self._conclude(ending)
        if now - self._last_feedback >= FEEDBACK_PERIOD:
            self._last_feedback = now
            self._publish_state()
            for goal_handle, _ in self._pending.values():
                feedback = MoveActuator.Feedback()
                feedback.value = self._bank.values[goal_handle.request.actuator]
                goal_handle.publish_feedback(feedback)

    def _publish_state(self) -> None:
        message = ActuatorStates()
        message.stamp = self.get_clock().now().to_msg()
        for name in self._bank.names:
            state = ActuatorState()
            state.name = name
            state.value = self._bank.reported(name)
            state.measured = self._bank.measured(name)
            state.moving = self._bank.moving(name)
            message.actuators.append(state)
        self._state_pub.publish(message)

    def _conclude(self, ending: Ending) -> None:
        pending = self._pending.pop(ending.move.ident, None)
        if pending is not None:
            pending[1].set_result(ending)
        if ending.code not in (Code.REACHED, Code.COMMANDED):
            self.get_logger().warning(f'{ending.move.actuator}: {ending.detail}')


def main() -> None:
    """Serve the simulated actuators."""
    rclpy.init()
    node = SimActuators()
    # Same cheap executor as the HAL: moves are coroutines awaiting a verdict
    # the control timer gives.
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

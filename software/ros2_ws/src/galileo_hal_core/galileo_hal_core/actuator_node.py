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

"""MoveActuator served on the HAL's own permission, over any actuator board."""

from __future__ import annotations

import time
from typing import Any, Callable, Dict, FrozenSet, Mapping, Optional, Tuple

from galileo_config.configuration import ActuatorConfig
from galileo_hal_core.actuators import ActuatorBank, Code, Ending, Mechanisms
from galileo_hal_core.authority import PREEMPTING_SOURCE
from galileo_interfaces.action import MoveActuator
from galileo_interfaces.msg import ActuatorState, ActuatorStates, HalStatus, LoadState
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future


# The HAL publishes its status every 0.1 s: a silent HAL grants nothing.
STATUS_MAX_AGE = 0.5
CONTROL_PERIOD = 0.02
FEEDBACK_PERIOD = 0.1
# How long a pump switched on waits for the drive to apply the carrying caps:
# a few state periods of both nodes (ADR-047).
LOAD_CONFIRMATION = 1.0
# How long a pump waits for the base to be seen at rest: the motion that just
# ended may not have reached this node's view of the HAL yet.
REST_WAIT = 0.5


class ActuatorNode(Node):
    """
    Move the actuators of robot.yaml through whichever board carries them out.

    Moving needs the permission the HAL grants the drive, read from its own
    status: refused armed, after the match and under emergency stop, and
    interrupted when it falls (ADR-029, ADR-033). No lease: an actuator moves
    while the robot drives, except a pump, switched on or off only at rest
    and while no route holds the motion lease; a
    pump switched on succeeds once the drive applies the carrying footprint
    and caps, so whatever follows already runs careful (ADR-047).
    """

    def __init__(
        self,
        node_name: str,
        mechanisms: Callable[[Mapping[str, ActuatorConfig]], Mechanisms],
    ) -> None:
        super().__init__(node_name)
        actuators = self._load_actuators()
        vacuums: Any = self.declare_parameter('load.vacuums', Parameter.Type.STRING_ARRAY).value
        self._vacuums: Tuple[str, ...] = tuple(vacuums or ())
        unknown = [name for name in self._vacuums if name not in actuators]
        if unknown:
            raise ValueError(f'load.vacuums names unknown actuators: {unknown}')
        self._mechanisms = mechanisms(actuators)
        self._bank = ActuatorBank(actuators, self._mechanisms)
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._status: Optional[HalStatus] = None
        self._status_received = -1.0
        self._last_feedback = 0.0
        # What actuators/state last said was moving: a move that starts or
        # ends is published at once, before its goal answers (ADR-047).
        self._published_moving: FrozenSet[str] = frozenset()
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
            f'Actuators: {", ".join(self._bank.names) or "none"}',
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
        status = self._status
        # Perception keeps the base from driving into an obstacle; a mechanism
        # moving in place is not what it guards (ADR-038).
        driving_only = (
            set(status.inhibit_causes) == {PREEMPTING_SOURCE}
            and not status.emergency_stop_active and status.state != HalStatus.FAULT
        )
        if not status.motion_permitted and not driving_only:
            return f'motion not permitted: {status.detail}'
        return ''

    async def _execute(self, goal_handle: Any) -> MoveActuator.Result:
        request = goal_handle.request
        result = MoveActuator.Result()
        refusal = self._refusal(time.monotonic())
        target, what = self._bank.resolve(request.actuator, request.position, request.value)
        if not refusal and target is None:
            refusal = what
        engaging = False
        if not refusal and request.actuator in self._vacuums:
            assert target is not None
            engaging = target > 0.0
            refusal = await self._pump_refusal(request.actuator, engaging)
        if refusal:
            goal_handle.abort()
            result.code, result.detail = Code.REFUSED, refusal
            return result
        assert target is not None
        move, replaced = self._bank.start(request.actuator, target, self._mechanism_time())
        if replaced is not None:
            self._conclude(replaced)
        self._publish_state()
        verdict: Future[Ending] = Future()
        self._pending[move.ident] = (goal_handle, verdict)
        self.get_logger().info(f'{request.actuator} -> {what}')
        ending = await verdict
        assert ending is not None
        if engaging and ending.code in (Code.REACHED, Code.COMMANDED):
            ending = await self._confirm_carrying(ending)
        if ending.code in (Code.REACHED, Code.COMMANDED):
            goal_handle.succeed()
        elif ending.code is Code.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        result.code, result.detail, result.value = int(ending.code), ending.detail, ending.value
        return result

    async def _pump_refusal(self, actuator: str, engaging: bool) -> str:
        """Return why a pump may not switch now, or an empty string."""
        # A stone caught or dropped mid-route would change the footprint and
        # the caps of a motion already planned and running. A route holds the
        # motion lease from its first step to its last: between two of its
        # motions the base stops for an instant, the route still runs.
        on = self._bank.commands[actuator] > 0.0 or self._bank.moving(actuator)
        if engaging == on:
            return ''
        deadline = time.monotonic() + REST_WAIT
        while True:
            status = self._status
            if status is None or not (status.motion_active or status.lease_id):
                return ''
            if time.monotonic() >= deadline:
                return (f'{actuator}: pumps switch only while the base stands still, '
                        'outside any route')
            await self._sleep(CONTROL_PERIOD)

    async def _confirm_carrying(self, ending: Ending) -> Ending:
        """Hold a pump's success until the drive applies the carrying caps."""
        deadline = time.monotonic() + LOAD_CONFIRMATION
        while time.monotonic() < deadline:
            status = self._status
            if status is not None and status.load == LoadState.CARRYING:
                return ending
            await self._sleep(CONTROL_PERIOD)
        return Ending(
            ending.move, Code.INTERRUPTED,
            'the pump runs, but the drive did not confirm the carrying footprint and caps',
            ending.value,
        )

    async def _sleep(self, duration: float) -> None:
        wake: Future[None] = Future()

        def done() -> None:
            if not wake.done():
                wake.set_result(None)

        timer = self.create_timer(duration, done, clock=self._steady)
        try:
            await wake
        finally:
            self.destroy_timer(timer)

    def _mechanism_time(self) -> float:
        # A mechanism moves in the time of its world: simulated in Gazebo,
        # where it lags the wall clock whenever the simulation does, and the
        # system's on the robot. Judged on the wall clock, a lift that a slow
        # simulation had barely moved read as stuck and was held down under
        # a stack (ADR-054). Freshness stays on the monotonic clock.
        return self.get_clock().now().nanoseconds * 1e-9

    def _step(self) -> None:
        now = time.monotonic()
        moved = self._mechanism_time()
        self._mechanisms.update(moved)
        for ident, (goal_handle, _) in list(self._pending.items()):
            if goal_handle.is_cancel_requested:
                ending = self._bank.cancel(ident)
                if ending is not None:
                    self._conclude(ending)
        refusal = self._refusal(now)
        endings = self._bank.interrupt(refusal) if refusal else self._bank.settle(moved)
        for ending in endings:
            self._conclude(ending)
        if self._moving() != self._published_moving:
            self._publish_state()
        if now - self._last_feedback >= FEEDBACK_PERIOD:
            self._last_feedback = now
            self._publish_state()
            for goal_handle, _ in self._pending.values():
                feedback = MoveActuator.Feedback()
                feedback.value = self._bank.reported(goal_handle.request.actuator)
                goal_handle.publish_feedback(feedback)

    def _moving(self) -> FrozenSet[str]:
        return frozenset(name for name in self._bank.names if self._bank.moving(name))

    def _publish_state(self) -> None:
        self._published_moving = self._moving()
        message = ActuatorStates()
        message.stamp = self.get_clock().now().to_msg()
        for name in self._bank.names:
            state = ActuatorState()
            state.name = name
            state.value = self._bank.reported(name)
            state.measured = self._bank.measured(name)
            state.moving = self._bank.moving(name)
            state.in_place = self._bank.in_place(name)
            message.actuators.append(state)
        self._state_pub.publish(message)

    def _conclude(self, ending: Ending) -> None:
        pending = self._pending.pop(ending.move.ident, None)
        if pending is not None:
            pending[1].set_result(ending)
        if ending.code not in (Code.REACHED, Code.COMMANDED):
            self.get_logger().warning(f'{ending.move.actuator}: {ending.detail}')

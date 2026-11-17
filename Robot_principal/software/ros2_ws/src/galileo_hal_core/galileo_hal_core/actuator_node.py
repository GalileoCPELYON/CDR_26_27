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
from typing import Any, Callable, Dict, FrozenSet, List, Mapping, Optional, Tuple

from galileo_config.configuration import ActuatorConfig
from galileo_hal_core.actuators import ActuatorBank, Code, Ending, Mechanisms
from galileo_hal_core.authority import PREEMPTING_SOURCE
from galileo_hal_core.gripper_guard import Actuated, GripperGuard
from galileo_interfaces.action import MoveActuator
from galileo_interfaces.msg import ActuatorState, ActuatorStates, HalStatus, LoadState
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from sensor_msgs.msg import JointState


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
    while the robot drives, except a pump, switched on or off, and the
    gripper's drawer (ADR-075), only at rest and while no route holds the
    motion lease; a pump switched on succeeds once the drive applies the carrying footprint
    and caps, so whatever follows already runs careful (ADR-047).

    A group of actuators, such as a row of suction circuits, moves its
    members to one named position as a single goal; the gripper's interlocks
    refuse what its mechanics forbid (ADR-068). The measured joints are
    published on joint_states, for the robot model.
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
        self._groups = self._load_groups(actuators)
        # The drawer, which moves only at rest: the robot drives drawer in.
        self._drawer = ''
        self._guard = self._load_guard(actuators)
        self._mechanisms = mechanisms(actuators)
        self._bank = ActuatorBank(actuators, self._mechanisms)
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._status: Optional[HalStatus] = None
        self._status_received = -1.0
        self._last_feedback = 0.0
        # What actuators/state last said was moving: a move that starts or
        # ends is published at once, before its goal answers (ADR-047).
        self._published_moving: FrozenSet[str] = frozenset()
        # Moves in flight: the goal waiting on each, its verdict to come, and
        # the actuator it moves (one goal moves every member of a group).
        self._pending: Dict[int, Tuple[Any, Future[Ending], str]] = {}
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
        self._joints = self._load_joints(actuators)
        self._joint_pub = self.create_publisher(
            JointState, 'joint_states',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        ) if self._joints else None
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

    def _load_groups(
        self, actuators: Mapping[str, ActuatorConfig],
    ) -> Dict[str, Tuple[str, ...]]:
        names: Any = self.declare_parameter(
            'actuator_groups.names', Parameter.Type.STRING_ARRAY).value
        groups = {}
        for group in names or ():
            members: Any = self.declare_parameter(
                f'actuator_groups.{group}.members', Parameter.Type.STRING_ARRAY).value
            if not members or any(member not in actuators for member in members):
                raise ValueError(f'actuator_groups.{group}.members names unknown actuators')
            if group in actuators:
                raise ValueError(f'actuator group {group!r} shadows an actuator')
            groups[group] = tuple(members)
        return groups

    def _load_guard(self, actuators: Mapping[str, ActuatorConfig]) -> Optional[GripperGuard]:
        values: Dict[str, Any] = {
            key: self.declare_parameter(f'gripper.{key}', kind).value
            for key, kind in (
                ('lift', Parameter.Type.STRING),
                ('plate', Parameter.Type.STRING),
                ('drawer', Parameter.Type.STRING),
                ('turning_lift_min', Parameter.Type.DOUBLE),
                ('turning_lift_max', Parameter.Type.DOUBLE),
                ('turning_lift_loaded_min', Parameter.Type.DOUBLE),
                ('turning_lift_loaded_max', Parameter.Type.DOUBLE),
                ('loaded_lift_max', Parameter.Type.DOUBLE),
            )
        }
        if all(value is None for value in values.values()):
            return None
        if any(value is None for value in values.values()):
            raise ValueError('gripper.* is incomplete: use galileo_config')
        lift, plate, drawer = values['lift'], values['plate'], values['drawer']
        if any(name not in actuators for name in (lift, plate, drawer)):
            raise ValueError('gripper.lift, gripper.plate and gripper.drawer must name actuators')
        plate_circuits: Any = self.declare_parameter(
            'gripper.plate_vacuums', Parameter.Type.STRING_ARRAY).value or []
        if any(name not in self._vacuums for name in plate_circuits):
            raise ValueError('gripper.plate_vacuums must name circuits of load.vacuums')
        construction: Any = self.declare_parameter(
            'gripper.construction_lift', Parameter.Type.STRING_ARRAY).value or []
        unknown = [name for name in construction if name not in actuators[lift].positions]
        if unknown:
            raise ValueError(f'gripper.construction_lift names unknown lift positions: {unknown}')
        self._drawer = drawer
        return GripperGuard(
            lift=lift, plate=plate, drawer=drawer,
            turning=(values['turning_lift_min'], values['turning_lift_max']),
            turning_loaded=(values['turning_lift_loaded_min'],
                            values['turning_lift_loaded_max']),
            loaded_lift_max=values['loaded_lift_max'],
            circuits=self._vacuums,
            plate_circuits=tuple(plate_circuits),
            drawer_out=actuators[drawer].maximum,
            lift_tolerance=actuators[lift].tolerance,
            plate_tolerance=actuators[plate].tolerance,
            drawer_tolerance=actuators[drawer].tolerance,
            construction=frozenset(construction),
        )

    def _load_joints(self, actuators: Mapping[str, ActuatorConfig]) -> Dict[str, str]:
        names: Any = self.declare_parameter(
            'joint_states.actuators', Parameter.Type.STRING_ARRAY).value or []
        joints: Any = self.declare_parameter(
            'joint_states.joints', Parameter.Type.STRING_ARRAY).value or []
        if len(names) != len(joints) or any(name not in actuators for name in names):
            raise ValueError('joint_states.actuators must pair known actuators with joints')
        return dict(zip(names, joints))

    def _actuated(self, name: str) -> Actuated:
        return Actuated(self._bank.commands[name], self._bank.reported(name),
                        self._bank.moving(name))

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
        members = self._groups.get(request.actuator, (request.actuator,))
        refusal = self._refusal(time.monotonic())
        targets: Dict[str, float] = {}
        what = ''
        for member in members:
            if refusal:
                break
            target, what = self._bank.resolve(member, request.position, request.value)
            if target is None:
                refusal = what
                break
            targets[member] = target
            if request.home:
                refusal = self._bank.home_refusal(member)
            if self._guard is not None and not refusal:
                refusal = self._guard.refusal(member, target, self._actuated, request.position)
            if self._guard is not None and not refusal and request.home:
                # A homing runs down to the reference, the bottom of the stroke.
                refusal = self._guard.refusal(
                    member, self._bank.lowest(member), self._actuated)
        engaging = False
        for member, target in targets.items():
            if refusal:
                break
            if member in self._vacuums:
                engaging = engaging or target > 0.0
                refusal = await self._pump_refusal(member, target > 0.0)
            elif member == self._drawer:
                refusal = await self._drawer_refusal(member)
        if refusal:
            goal_handle.abort()
            result.code, result.detail = Code.REFUSED, refusal
            return result
        now = self._mechanism_time()
        verdicts: List[Future[Ending]] = []
        for member, target in targets.items():
            move, replaced = self._bank.start(member, target, now, home=request.home)
            if replaced is not None:
                self._conclude(replaced)
            verdict: Future[Ending] = Future()
            self._pending[move.ident] = (goal_handle, verdict, member)
            verdicts.append(verdict)
        self._publish_state()
        self.get_logger().info(
            f'{request.actuator} -> {what}' + (', homed again first' if request.home else ''))
        endings: List[Ending] = []
        for verdict in verdicts:
            ended = await verdict
            assert ended is not None
            endings.append(ended)
        # A group fails with its first member that failed.
        ending = next((ended for ended in endings
                       if ended.code not in (Code.REACHED, Code.COMMANDED)), endings[0])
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
        if engaging == on or await self._at_rest():
            return ''
        return (f'{actuator}: pumps switch only while the base stands still, '
                'outside any route')

    async def _drawer_refusal(self, actuator: str) -> str:
        """Return why the drawer may not move now, or an empty string."""
        # Out, the drawer reaches past the footprint every admission checks:
        # the HAL drives only with it in (ADR-075), and it moves only at rest.
        if await self._at_rest():
            return ''
        return f'{actuator}: moves only while the base stands still, outside any route'

    async def _at_rest(self) -> bool:
        """Return whether the base is seen at rest, outside any route, within REST_WAIT."""
        # A route holds the motion lease from its first step to its last:
        # between two of its motions the base stops for an instant, the route
        # still runs.
        deadline = time.monotonic() + REST_WAIT
        while True:
            status = self._status
            if status is None or not (status.motion_active or status.lease_id):
                return True
            if time.monotonic() >= deadline:
                return False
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
        for ident, (goal_handle, _, _) in list(self._pending.items()):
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
            self._publish_joints()
            # One feedback per goal: a group reports its first member.
            fed = set()
            for goal_handle, _, actuator in self._pending.values():
                if id(goal_handle) in fed:
                    continue
                fed.add(id(goal_handle))
                feedback = MoveActuator.Feedback()
                feedback.value = self._bank.reported(actuator)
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

    def _publish_joints(self) -> None:
        if self._joint_pub is None:
            return
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        for actuator, joint in self._joints.items():
            message.name.append(joint)
            message.position.append(self._bank.reported(actuator))
        self._joint_pub.publish(message)

    def _conclude(self, ending: Ending) -> None:
        pending = self._pending.pop(ending.move.ident, None)
        if pending is not None:
            pending[1].set_result(ending)
        if ending.code not in (Code.REACHED, Code.COMMANDED):
            self.get_logger().warning(f'{ending.move.actuator}: {ending.detail}')

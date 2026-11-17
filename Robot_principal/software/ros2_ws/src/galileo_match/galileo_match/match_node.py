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

"""ROS side of the match cycle: observe, advance, grant or withhold motion."""

from __future__ import annotations

import math
import time
from typing import Any, List, Optional

from builtin_interfaces.msg import Time
from galileo_interfaces.msg import (
    ActuatorStates, HalStatus, LocalizationState, MatchState, StartCord,
)
from galileo_interfaces.srv import SetMatchSide, SetMotionPermit
from galileo_match.cycle import Cord, MatchCycle, Observations, Side
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


# The HAL publishes its status at 10 Hz: older than this, it is not answering.
STATUS_MAX_AGE = 0.5
PERMIT_SOURCE = 'match'
FLOAT_PARAMETERS = (
    'match.duration', 'arming.max_position_bound', 'permit.period',
    'permit.duration', 'start_cord.max_age',
)


def _to_time(seconds: float) -> Time:
    stamp = Time()
    stamp.sec = int(seconds)
    stamp.nanosec = int(round((seconds - int(seconds)) * 1e9)) % 1_000_000_000
    return stamp


class Match(Node):
    """Sole authority of side, start and end of the match (ADR-029)."""

    def __init__(self) -> None:
        super().__init__('match')
        read_only = ParameterDescriptor(read_only=True)
        for name in FLOAT_PARAMETERS:
            self.declare_parameter(name, math.nan, read_only)
        self.declare_parameter('side', 'yellow', read_only)
        value = {name: float(self.get_parameter(name).value) for name in FLOAT_PARAMETERS}
        side = str(self.get_parameter('side').value)
        if side not in ('yellow', 'blue'):
            raise ValueError("side must be 'yellow' or 'blue'")
        for name in ('permit.period', 'start_cord.max_age'):
            if not math.isfinite(value[name]) or value[name] <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
        self._permit_duration = value['permit.duration']
        # A grant must outlive the next renewal, and the HAL caps its life.
        if not (value['permit.period'] < self._permit_duration
                <= SetMotionPermit.Request.MAX_DURATION):
            raise ValueError('permit.duration must exceed permit.period and stay within '
                             'SetMotionPermit.MAX_DURATION')
        self._cord_max_age = value['start_cord.max_age']
        self._cycle = MatchCycle(
            duration=value['match.duration'],
            max_position_bound=value['arming.max_position_bound'],
            side=Side.BLUE if side == 'blue' else Side.YELLOW,
        )
        self._status: Optional[HalStatus] = None
        self._status_received = -math.inf
        self._localization: Optional[LocalizationState] = None
        self._cord: Optional[StartCord] = None
        self._cord_received = -math.inf
        self._actuators: Optional[ActuatorStates] = None
        self._actuators_received = -math.inf
        self._published: Optional[tuple] = None

        state_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._state_pub = self.create_publisher(MatchState, 'match/state', state_qos)
        self.create_subscription(HalStatus, 'hal/status', self._on_status, state_qos)
        self.create_subscription(
            LocalizationState, 'localization/state', self._on_localization, state_qos,
        )
        self.create_subscription(StartCord, 'match_io/start_cord', self._on_cord, state_qos)
        self.create_subscription(
            ActuatorStates, 'actuators/state', self._on_actuators,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self._permit = self.create_client(SetMotionPermit, 'motion/permit')
        self.create_service(SetMatchSide, 'match/set_side', self._on_set_side)
        self.create_service(Trigger, 'match/arm', self._on_arm)
        self.create_service(Trigger, 'match/disarm', self._on_disarm)
        self.create_service(Trigger, 'match/reset', self._on_reset)
        # Renewal on steady time: a paused /clock must not keep a grant alive,
        # while the match clock itself follows ROS time.
        self.create_timer(
            value['permit.period'], self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self._publish_state(self._observations())
        self.get_logger().info(
            f'Match cycle ready: {self._cycle.duration:.0f} s, side {side}',
        )

    def _on_status(self, message: HalStatus) -> None:
        self._status = message
        self._status_received = time.monotonic()

    def _on_localization(self, message: LocalizationState) -> None:
        self._localization = message

    def _on_actuators(self, message: ActuatorStates) -> None:
        self._actuators = message
        self._actuators_received = time.monotonic()

    def _on_cord(self, message: StartCord) -> None:
        self._cord = message
        self._cord_received = time.monotonic()

    def _observations(self) -> Observations:
        now = time.monotonic()
        status = self._status if now - self._status_received <= STATUS_MAX_AGE else None
        localization = self._localization
        actuators = (self._actuators if now - self._actuators_received <= STATUS_MAX_AGE
                     else None)
        cord = self._cord
        try:
            cord_state = Cord(int(cord.state)) if cord is not None else Cord.UNKNOWN
        except ValueError:
            cord_state = Cord.UNKNOWN
        return Observations(
            hal_ready=status is not None and status.state == HalStatus.READY,
            hal_busy=status is not None and status.state == HalStatus.BUSY,
            estop_active=status is not None and bool(status.emergency_stop_active),
            cord=cord_state,
            cord_fresh=cord is not None and now - self._cord_received <= self._cord_max_age,
            pose_valid=localization is not None and bool(localization.valid),
            position_bound=(
                max(localization.error_bound_x, localization.error_bound_y)
                if localization is not None else None
            ),
            # The HAL is not ready without the actuators it needs heard; a
            # fresh report says which mechanism has not reached its command.
            misplaced=tuple(
                state.name for state in actuators.actuators if not state.in_place
            ) if actuators is not None else (),
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self) -> None:
        seen = self._observations()
        if self._cycle.update(seen, self._now()):
            self.get_logger().info(
                f'Match {self._cycle.state.name.lower()}'
                + (f' ({self._cycle.end.name.lower()})' if self._cycle.end else ''),
            )
        self._send_permit()
        self._publish_state(seen)

    def _send_permit(self) -> None:
        status = self._status
        if status is None or not status.session_id or not self._permit.service_is_ready():
            return
        request = SetMotionPermit.Request()
        issued = time.time()
        # Wall time in nanoseconds keeps growing across restarts of this node,
        # which the HAL requires of a source within one of its sessions.
        request.sequence = time.time_ns()
        request.issued_at = _to_time(issued)
        request.session_id = status.session_id
        request.source = PERMIT_SOURCE
        request.allowed = self._cycle.motion_allowed
        request.duration = self._permit_duration
        self._permit.call_async(request)

    def _publish_state(self, seen: Observations) -> None:
        blockers: List[str] = self._cycle.blockers(seen)
        cycle = self._cycle
        snapshot = (cycle.state, cycle.side, cycle.end, cycle.started_at, tuple(blockers))
        if snapshot == self._published:
            return
        self._published = snapshot
        message = MatchState()
        message.state = int(cycle.state)
        message.side = int(cycle.side)
        if cycle.started_at is not None:
            message.started_at = _to_time(cycle.started_at)
        message.duration = float(cycle.duration)
        message.end_reason = int(cycle.end)
        message.arm_blockers = blockers
        self._state_pub.publish(message)

    def _after_request(self, accepted: bool, detail: str, response: Any) -> Any:
        response.success = accepted
        response.message = detail
        if accepted:
            self.get_logger().info(detail)
            # Withholding motion must not wait for the next renewal.
            self._send_permit()
            self._publish_state(self._observations())
        return response

    def _on_set_side(self, request: Any, response: Any) -> Any:
        try:
            side = Side(int(request.side))
        except ValueError:
            response.accepted, response.detail = False, f'unknown side {request.side}'
            return response
        response.accepted, response.detail = self._cycle.set_side(side)
        if response.accepted:
            self._publish_state(self._observations())
        return response

    def _on_arm(self, _request: Any, response: Any) -> Any:
        return self._after_request(*self._cycle.arm(self._observations()), response)

    def _on_disarm(self, _request: Any, response: Any) -> Any:
        return self._after_request(*self._cycle.disarm(), response)

    def _on_reset(self, _request: Any, response: Any) -> Any:
        return self._after_request(*self._cycle.reset(), response)


def main() -> None:
    """Run the match cycle."""
    rclpy.init()
    node = Match()
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

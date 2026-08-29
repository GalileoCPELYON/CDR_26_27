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

"""Execute a planned route using only the public HAL motion contract."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, List, Optional, Tuple

from galileo_config.geometry import is_pose_within_field, Pose, yaw_from_quaternion
from galileo_interfaces.action import GoToPose, NavigateTo
from galileo_interfaces.msg import MotionOutcome
from galileo_navigation.planner import (
    plan_straight_route,
    RouteConfig,
    validate_route_config,
)
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class Navigation(Node):
    """Turn a target pose into waypoints and drive them through the HAL."""

    def __init__(self) -> None:
        super().__init__('navigation')
        self._declare_parameters()
        self._load_parameters()

        self._route_lock = threading.Lock()
        self._route_active = False
        self._server: Optional[ActionServer] = None

        # The action client must be serviced while the server callback is
        # blocked waiting for its result, so the two live in different groups
        # under a multi-threaded executor.
        self._client_callbacks = ReentrantCallbackGroup()
        self._server_callbacks = ReentrantCallbackGroup()
        readiness_callbacks = MutuallyExclusiveCallbackGroup()

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._goto = ActionClient(
            self,
            GoToPose,
            '/motion/go_to_pose',
            callback_group=self._client_callbacks,
        )
        # Deadlines stay on monotonic wall time for the same reason the HAL
        # keeps them there: the layer must behave identically whichever backend
        # is answering.
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(
            0.2,
            self._advertise_when_ready,
            callback_group=readiness_callbacks,
            clock=self._steady_clock,
        )
        self.get_logger().info(
            'Navigation initialized; waiting for the HAL and a table pose'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('field.length_x', 0.0)
        self.declare_parameter('field.width_y', 0.0)
        self.declare_parameter('robot.footprint_radius', 0.0)
        self.declare_parameter('route.max_segment_length', 0.0)
        self.declare_parameter('route.arrival_tolerance', 0.0)
        self.declare_parameter('waypoint_timeout', 0.0)

    def _load_parameters(self) -> None:
        def value(name: str) -> Any:
            return self.get_parameter(name).value

        self._field_length = float(value('field.length_x'))
        self._field_width = float(value('field.width_y'))
        self._footprint_radius = float(value('robot.footprint_radius'))
        self._waypoint_timeout = float(value('waypoint_timeout'))
        self._route_config = RouteConfig(
            max_segment_length=float(value('route.max_segment_length')),
            arrival_tolerance=float(value('route.arrival_tolerance')),
        )
        positive = {
            'field.length_x': self._field_length,
            'field.width_y': self._field_width,
            'robot.footprint_radius': self._footprint_radius,
            'waypoint_timeout': self._waypoint_timeout,
        }
        invalid = [
            name
            for name, item in positive.items()
            if not math.isfinite(item) or item <= 0.0
        ]
        if invalid:
            raise ValueError(f"parameters must be positive: {', '.join(invalid)}")
        validate_route_config(self._route_config)

    def _advertise_when_ready(self) -> None:
        """Announce navigation only once it can actually drive somewhere."""
        # Accepting a goal before the HAL answers or before a table pose exists
        # would turn a startup race into a mission failure at the worst moment.
        if self._server is not None:
            return
        if not self._goto.server_is_ready():
            return
        if self._table_pose() is None:
            return
        self._server = ActionServer(
            self,
            NavigateTo,
            '/navigation/navigate_to',
            execute_callback=self._execute_route,
            goal_callback=self._admit_route,
            cancel_callback=self._accept_cancel,
            callback_group=self._server_callbacks,
        )
        self.get_logger().info('Navigation is READY')

    def _table_pose(self) -> Optional[Pose]:
        """Read the public REP-105 pose, never a backend-private topic."""
        try:
            transform = self._tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                rclpy.time.Time(),
            )
        except Exception:  # tf2 raises several unrelated lookup errors
            return None
        return Pose(
            x=float(transform.transform.translation.x),
            y=float(transform.transform.translation.y),
            theta=yaw_from_quaternion(transform.transform.rotation),
        )

    def _admit_route(self, request: NavigateTo.Goal) -> GoalResponse:
        target = Pose(
            float(request.target.x),
            float(request.target.y),
            float(request.target.theta),
        )
        if not is_pose_within_field(
            target,
            self._field_length,
            self._field_width,
            self._footprint_radius,
        ):
            self.get_logger().warning(
                'Route rejected: target is invalid or outside field bounds'
            )
            return GoalResponse.REJECT
        if self._table_pose() is None:
            self.get_logger().warning('Route rejected: no table pose available')
            return GoalResponse.REJECT
        with self._route_lock:
            if self._route_active:
                self.get_logger().warning(
                    'Route rejected: another route is already running'
                )
                return GoalResponse.REJECT
            self._route_active = True
        return GoalResponse.ACCEPT

    @staticmethod
    def _accept_cancel(_goal: Any) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_route(self, goal_handle: Any) -> NavigateTo.Result:
        result = NavigateTo.Result()
        try:
            code, detail = self._drive_route(goal_handle)
            if code == MotionOutcome.SUCCEEDED:
                goal_handle.succeed()
            elif code == MotionOutcome.CANCELED:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            result.outcome = self._outcome(code, detail)
            return result
        except Exception as error:  # defensive boundary around a robot command
            self.get_logger().error(f'Route failed internally: {error}')
            goal_handle.abort()
            result.outcome = self._outcome(
                MotionOutcome.INTERNAL_ERROR,
                str(error),
            )
            return result
        finally:
            with self._route_lock:
                self._route_active = False

    def _drive_route(self, goal_handle: Any) -> Tuple[int, str]:
        start = self._table_pose()
        if start is None:
            return MotionOutcome.ODOM_STALE, 'no table pose to plan from'
        target = Pose(
            float(goal_handle.request.target.x),
            float(goal_handle.request.target.y),
            float(goal_handle.request.target.theta),
        )
        route = plan_straight_route(start, target, self._route_config)
        self.get_logger().info(
            f'Route planned: {len(route)} waypoint(s) to '
            f'x={target.x:.3f} y={target.y:.3f}'
        )
        for index, waypoint in enumerate(route):
            self._publish_feedback(goal_handle, index, route, waypoint)
            code, detail = self._drive_waypoint(goal_handle, waypoint)
            if code != MotionOutcome.SUCCEEDED:
                # The HAL verdict is propagated untranslated: strategy must be
                # able to tell an obstacle from a timeout without guessing.
                return code, f'waypoint {index + 1}/{len(route)}: {detail}'
        return MotionOutcome.SUCCEEDED, 'route completed'

    def _publish_feedback(
        self,
        goal_handle: Any,
        index: int,
        route: List[Pose],
        waypoint: Pose,
    ) -> None:
        message = NavigateTo.Feedback()
        message.waypoint_index = index
        message.waypoint_count = len(route)
        message.waypoint.x = waypoint.x
        message.waypoint.y = waypoint.y
        message.waypoint.theta = waypoint.theta
        goal_handle.publish_feedback(message)

    def _drive_waypoint(
        self,
        goal_handle: Any,
        waypoint: Pose,
    ) -> Tuple[int, str]:
        motion = GoToPose.Goal()
        motion.target.x = waypoint.x
        motion.target.y = waypoint.y
        motion.target.theta = waypoint.theta
        handle, admission_timed_out = self._await(
            self._goto.send_goal_async(motion),
            goal_handle,
            self._waypoint_timeout,
        )
        # Once a goal request has left this process, timing out locally is not
        # enough to prove that the HAL did not accept it. Wait for the handle,
        # then cancel and drain any late acceptance before releasing the route.
        if admission_timed_out:
            if handle.accepted:
                self._cancel_and_drain(handle, goal_handle)
            return (
                MotionOutcome.TIMEOUT,
                'the HAL did not answer the goal before the waypoint deadline',
            )
        if goal_handle.is_cancel_requested:
            if handle.accepted:
                return self._cancel_and_drain(handle, goal_handle)
            return MotionOutcome.CANCELED, 'route canceled before HAL acceptance'
        if not handle.accepted:
            return MotionOutcome.BLOCKED, 'the HAL rejected the waypoint'
        outcome, result_timed_out = self._await(
            handle.get_result_async(),
            goal_handle,
            self._waypoint_timeout,
            cancelable=handle,
        )
        if result_timed_out:
            return (
                MotionOutcome.TIMEOUT,
                'the HAL did not report a result before the waypoint deadline; '
                'the motion was canceled and drained',
            )
        return int(outcome.result.outcome.code), str(outcome.result.outcome.detail)

    def _cancel_and_drain(
        self,
        handle: Any,
        goal_handle: Any,
    ) -> Tuple[int, str]:
        """Cancel an accepted HAL goal and wait until it is no longer active."""
        # There is deliberately no second local timeout here. Returning while
        # the lower layer may still be driving would free _route_active and let
        # the caller start another route on top of an unsettled motion.
        handle.cancel_goal_async()
        outcome, _ = self._await(
            handle.get_result_async(),
            goal_handle,
            math.inf,
        )
        return int(outcome.result.outcome.code), str(outcome.result.outcome.detail)

    @staticmethod
    def _await(
        future: Any,
        goal_handle: Any,
        timeout: float,
        cancelable: Optional[Any] = None,
    ) -> Tuple[Any, bool]:
        """Wait for a HAL future and report whether its deadline was crossed."""
        done = threading.Event()
        future.add_done_callback(lambda _future: done.set())
        deadline = time.monotonic() + timeout
        forwarded = False
        timed_out = False
        while not done.wait(0.02):
            if not timed_out and time.monotonic() >= deadline:
                timed_out = True
            if (
                cancelable is not None
                and not forwarded
                and (goal_handle.is_cancel_requested or timed_out)
            ):
                # Cancelling a route means cancelling the motion it is running;
                # crossing the navigation deadline has the same safety rule.
                cancelable.cancel_goal_async()
                forwarded = True
        if not timed_out and time.monotonic() >= deadline:
            timed_out = True
        return future.result(), timed_out

    @staticmethod
    def _outcome(code: int, detail: str) -> MotionOutcome:
        outcome = MotionOutcome()
        outcome.code = int(code)
        outcome.detail = detail
        return outcome


def main() -> None:
    """Run navigation with concurrent server and client callbacks."""
    rclpy.init()
    node = Navigation()
    executor = MultiThreadedExecutor(num_threads=4)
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

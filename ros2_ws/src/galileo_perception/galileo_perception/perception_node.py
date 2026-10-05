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

"""ROS side of perception: see the table, and grant or withhold driving (ADR-038)."""

from __future__ import annotations

import math
import time
from typing import List, Optional, Tuple

from builtin_interfaces.msg import Time
from galileo_config.body import Footprint, MotionLimits
from galileo_config.geometry import compose_pose, inverse_pose, Pose, yaw_from_quaternion
from galileo_interfaces.msg import (
    HalStatus,
    LoadState,
    LocalizationState,
    Obstacle,
    Obstacles,
)
from galileo_interfaces.srv import SetMotionPermit
from galileo_perception.guard import at_rest, Body, body_of, Guard, hazard
from galileo_perception.scene import obstacles, on_table, Point, Scan, scan_points, transform
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


# The HAL publishes its status at 10 Hz: older than this, it is not answering.
STATUS_MAX_AGE = 0.5
PERMIT_SOURCE = 'perception'
PARAMETERS = (
    'field.length_x', 'field.width_y',
    'lidar.x', 'lidar.y', 'lidar.yaw',
    'guard.base_distance', 'guard.reaction_time', 'guard.deceleration',
    'guard.lateral_margin', 'guard.moving_speed', 'guard.turning_speed',
    'guard.turning_margin', 'guard.opponent_reach',
    'table.margin', 'table.max_position_bound', 'obstacles.gap',
    'scan.max_age', 'odom.max_age', 'permit.period', 'permit.duration',
)
POSITIVE = (
    'field.length_x', 'field.width_y', 'guard.reaction_time',
    'guard.deceleration', 'guard.moving_speed', 'guard.turning_speed',
    'table.max_position_bound', 'obstacles.gap', 'scan.max_age', 'odom.max_age',
    'permit.period',
)


def _to_time(seconds: float) -> Time:
    stamp = Time()
    stamp.sec = int(seconds)
    stamp.nanosec = int(round((seconds - int(seconds)) * 1e9)) % 1_000_000_000
    return stamp


class Perception(Node):
    """Publish what the LiDAR sees, and stop the robot short of it."""

    def __init__(self) -> None:
        super().__init__('perception')
        read_only = ParameterDescriptor(read_only=True)
        for name in PARAMETERS:
            self.declare_parameter(name, math.nan, read_only)
        value = {name: float(self.get_parameter(name).value) for name in PARAMETERS}
        if not all(math.isfinite(item) and item >= 0.0 for item in value.values()):
            raise ValueError('every perception parameter must be finite and non-negative')
        if not all(value[name] > 0.0 for name in POSITIVE):
            raise ValueError(f'{", ".join(POSITIVE)} must be positive')
        # A grant must outlive the next renewal, and the HAL caps its life.
        if not (value['permit.period'] < value['permit.duration']
                <= SetMotionPermit.Request.MAX_DURATION):
            raise ValueError('permit.duration must exceed permit.period and stay within '
                             'SetMotionPermit.MAX_DURATION')
        self._length, self._width = value['field.length_x'], value['field.width_y']
        # What the robot occupies and how hard it brakes come from robot/load:
        # until the HAL says, nothing is granted (ADR-045).
        self._body: Optional[Body] = None
        self._nominal_guard = Guard(*(value[f'guard.{name}'] for name in (
            'base_distance', 'reaction_time', 'deceleration', 'lateral_margin',
            'moving_speed', 'turning_speed', 'turning_margin', 'opponent_reach',
        )))
        self._guard = self._nominal_guard
        self._mount = Pose(value['lidar.x'], value['lidar.y'], value['lidar.yaw'])
        self._margin = value['table.margin']
        self._max_bound = value['table.max_position_bound']
        self._gap = value['obstacles.gap']
        self._scan_max_age = value['scan.max_age']
        self._odom_max_age = value['odom.max_age']
        self._permit_duration = value['permit.duration']

        # Odometry pose, linear and angular speed: the continuous frame keeps
        # points still while the robot moves between two turns of the LiDAR.
        self._odom: Optional[Tuple[Pose, float, float]] = None
        self._odom_received = -math.inf
        self._localization: Optional[LocalizationState] = None
        # Returns of the latest turn, in the odometry frame.
        self._points: List[Point] = []
        self._scan_received = -math.inf
        self._status: Optional[HalStatus] = None
        self._status_received = -math.inf
        self._allowed: Optional[bool] = None

        state_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._obstacles_pub = self.create_publisher(
            Obstacles, 'perception/obstacles',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, 'odom', self._on_odom,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_subscription(
            LocalizationState, 'localization/state', self._on_localization, state_qos,
        )
        self.create_subscription(HalStatus, 'hal/status', self._on_status, state_qos)
        self.create_subscription(LoadState, 'robot/load', self._on_load, state_qos)
        self._permit = self.create_client(SetMotionPermit, 'motion/permit')
        # Renewal on steady time: a paused /clock must not keep a grant alive.
        self.create_timer(
            value['permit.period'], self._renew, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.get_logger().info('Perception ready: motion withheld until the LiDAR is seen')

    def _on_status(self, message: HalStatus) -> None:
        self._status = message
        self._status_received = time.monotonic()

    def _on_load(self, message: LoadState) -> None:
        if message.state not in (LoadState.EMPTY, LoadState.CARRYING):
            return
        try:
            footprint = Footprint(tuple((point.x, point.y) for point in message.footprint.points))
            limits = MotionLimits(
                message.limits.linear_speed, message.limits.angular_speed,
                message.limits.linear_acceleration, message.limits.angular_acceleration,
            )
        except ValueError as error:
            self.get_logger().error(f'robot/load ignored: {error}')
            return
        self._guard = self._nominal_guard.braking_within(limits)
        self._body = body_of(footprint)
        self._evaluate()

    def _on_localization(self, message: LocalizationState) -> None:
        self._localization = message

    def _on_odom(self, message: Odometry) -> None:
        pose = message.pose.pose
        self._odom = (
            Pose(pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation)),
            float(message.twist.twist.linear.x), float(message.twist.twist.angular.z),
        )
        self._odom_received = time.monotonic()
        self._evaluate()

    def _on_scan(self, message: LaserScan) -> None:
        if self._odom is None:
            return
        laser = compose_pose(self._odom[0], self._mount)
        points = transform(scan_points(Scan(
            message.angle_min, message.angle_increment,
            message.range_min, message.range_max, message.ranges,
        )), laser)
        localization = self._localization
        map_from_odom = Pose(0.0, 0.0, 0.0)
        filtered = False
        if localization is not None:
            correction = localization.map_from_odom
            map_from_odom = Pose(correction.x, correction.y, correction.theta)
            # An uncertain pose cannot tell a referee beyond the border from an
            # opponent near it: then everything seen counts.
            filtered = bool(localization.valid) and max(
                localization.error_bound_x, localization.error_bound_y,
            ) <= self._max_bound
        table = transform(points, map_from_odom)
        if filtered:
            kept = [
                (point, place) for point, place in zip(points, table)
                if on_table(place, self._length, self._width, self._margin)
            ]
            points, table = [point for point, _ in kept], [place for _, place in kept]
        self._points = points
        self._scan_received = time.monotonic()
        self._publish(message.header.stamp, filtered, table)
        self._evaluate()

    def _publish(self, stamp: Time, filtered: bool, table: List[Point]) -> None:
        message = Obstacles()
        message.stamp = stamp
        message.table_filtered = filtered
        for found in obstacles(table, self._gap):
            message.obstacles.append(Obstacle(x=found.x, y=found.y, radius=found.radius))
        self._obstacles_pub.publish(message)

    def _hazard(self) -> str:
        now = time.monotonic()
        if self._odom is None or now - self._odom_received > self._odom_max_age:
            return 'no fresh odometry: the robot cannot place what it sees'
        if now - self._scan_received > self._scan_max_age:
            return 'no fresh LiDAR scan: the robot is blind'
        if self._body is None:
            return 'no robot/load yet: what the robot occupies is unknown'
        pose, linear, angular = self._odom
        here = transform(self._points, inverse_pose(pose))
        reason = hazard(here, linear, angular, self._body, self._guard)
        # Braking shrinks the stopping distance faster than the gap: without
        # this, the grant would flicker back while the robot still rolls.
        if not reason and self._allowed is False and not at_rest(linear, angular, self._guard):
            return 'still stopping'
        return reason

    def _evaluate(self) -> None:
        reason = self._hazard()
        allowed = not reason
        if allowed == self._allowed:
            return
        self._allowed = allowed
        if allowed:
            self.get_logger().info('Motion granted: the way is clear')
        else:
            self.get_logger().warning(f'Motion withheld: {reason}')
        # Withholding motion must not wait for the next renewal.
        self._send_permit()

    def _renew(self) -> None:
        self._evaluate()
        self._send_permit()

    def _send_permit(self) -> None:
        status = self._status
        if (status is None or not status.session_id
                or time.monotonic() - self._status_received > STATUS_MAX_AGE
                or not self._permit.service_is_ready()):
            return
        request = SetMotionPermit.Request()
        issued = time.time()
        # Wall time in nanoseconds keeps growing across restarts of this node,
        # which the HAL requires of a source within one of its sessions.
        request.sequence = time.time_ns()
        request.issued_at = _to_time(issued)
        request.session_id = status.session_id
        request.source = PERMIT_SOURCE
        request.allowed = bool(self._allowed)
        request.duration = self._permit_duration
        self._permit.call_async(request)


def main() -> None:
    """Run perception."""
    rclpy.init()
    node = Perception()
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

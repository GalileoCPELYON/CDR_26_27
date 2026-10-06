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

"""Simulation only: place opponents in Gazebo and scan them without rendering."""

from __future__ import annotations

import math
import random
from typing import Any, List, Optional, Tuple

from galileo_config.geometry import compose_pose, Pose, yaw_from_quaternion
from galileo_sim_opponents.lidar import Beams, cast, Circle
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    qos_profile_sensor_data,
    QoSProfile,
    ReliabilityPolicy,
)
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
from sensor_msgs.msg import LaserScan


FLOAT_PARAMETERS = (
    'lidar.x', 'lidar.y', 'lidar.yaw', 'lidar.range_min', 'lidar.range_max',
    'lidar.scan_rate', 'lidar.range_noise_stddev', 'lidar.height',
    'opponent.radius', 'opponent.height', 'opponent.mast_radius', 'opponent.mast_height',
)
# Where an opponent no longer on the table waits, well off it.
PARKING = (-1.0, -1.0)


def _cylinder(name: str, radius: float, bottom: float, top: float) -> str:
    geometry = (f'<cylinder><radius>{radius}</radius>'
                f'<length>{top - bottom}</length></cylinder>')
    return (
        f'<link name="{name}"><pose>0 0 {(bottom + top) / 2.0} 0 0 0</pose>'
        f'<collision name="collision"><geometry>{geometry}</geometry></collision>'
        f'<visual name="visual"><geometry>{geometry}</geometry><material>'
        '<diffuse>0.8 0.1 0.1 1</diffuse></material></visual></link>'
    )


def opponent_sdf(radius: float, height: float, mast_radius: float, mast_height: float) -> str:
    """Return a static opponent robot: its body, and its beacon mast above it."""
    return (
        '<sdf version="1.10"><model name="opponent"><static>true</static>'
        + _cylinder('body', radius, 0.0, height)
        + _cylinder('mast', mast_radius, height, mast_height)
        + '</model></sdf>'
    )


def seen_radius(
    scan_height: float, radius: float, height: float, mast_radius: float, mast_height: float,
) -> float:
    """Return the radius of the opponent the scan plane cuts, or 0 above it."""
    if scan_height < height:
        return radius
    return mast_radius if scan_height < mast_height else 0.0


class Opponents(Node):
    """Serve ``sim/opponents`` in Gazebo, and publish what the LiDAR sees of them."""

    def __init__(self) -> None:
        super().__init__('sim_opponents')
        read_only = ParameterDescriptor(read_only=True)
        for name in FLOAT_PARAMETERS:
            self.declare_parameter(name, math.nan, read_only)
        self.declare_parameter('lidar.samples', 0, read_only)
        self.declare_parameter('frame_id', 'laser', read_only)
        self.declare_parameter('publish_scan', True, read_only)
        self.declare_parameter('seed', '', read_only)
        value = {name: float(self.get_parameter(name).value) for name in FLOAT_PARAMETERS}
        if not all(math.isfinite(item) for item in value.values()):
            raise ValueError('every opponent and LiDAR parameter must be set: use galileo_config')
        self._beams = Beams(
            int(self.get_parameter('lidar.samples').value),
            value['lidar.range_min'], value['lidar.range_max'],
            value['lidar.range_noise_stddev'],
        )
        if self._beams.samples <= 0 or value['lidar.scan_rate'] <= 0.0:
            raise ValueError('the LiDAR needs samples and a scan rate')
        self._mount = Pose(value['lidar.x'], value['lidar.y'], value['lidar.yaw'])
        self._scan_time = 1.0 / value['lidar.scan_rate']
        shape = (value['opponent.radius'], value['opponent.height'],
                 value['opponent.mast_radius'], value['opponent.mast_height'])
        if not 0.0 < shape[2] <= shape[0] or not 0.0 < shape[1] < shape[3]:
            raise ValueError('an opponent is a body with a thinner, taller mast above it')
        # What the scan plane cuts of each opponent: its body, or only its mast.
        self._radius = seen_radius(value['lidar.height'], *shape)
        self._sdf = opponent_sdf(*shape)
        self._frame = str(self.get_parameter('frame_id').value)
        self._draw = random.Random(str(self.get_parameter('seed').value) or None)

        self._robot: Optional[Pose] = None
        # Where each opponent is wanted; None once it has left the table.
        self._wanted: List[Optional[Tuple[float, float]]] = []
        # Whether each opponent exists in Gazebo; None while it is being created.
        self._spawned: List[Optional[bool]] = []

        self._spawn = self.create_client(SpawnEntity, 'sim/create_entity')
        self._set_pose = self.create_client(SetEntityPose, 'sim/set_entity_pose')
        self.create_subscription(
            Odometry, 'sim/odom_raw', self._on_truth,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_subscription(
            PoseArray, 'sim/opponents', self._on_opponents,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        if bool(self.get_parameter('publish_scan').value):
            self._scan_pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
            # On the simulated clock: the sensor turns with the simulated world.
            self.create_timer(self._scan_time, self._publish_scan)

    def _on_truth(self, message: Odometry) -> None:
        pose = message.pose.pose
        self._robot = Pose(
            pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation),
        )

    def _on_opponents(self, message: PoseArray) -> None:
        wanted = [(pose.position.x, pose.position.y) for pose in message.poses]
        for index in range(max(len(wanted), len(self._wanted))):
            target = wanted[index] if index < len(wanted) else None
            if index == len(self._wanted):
                self._wanted.append(None)
                self._spawned.append(False)
            if target != self._wanted[index]:
                self._wanted[index] = target
                self._place(index)

    def _name(self, index: int) -> str:
        return f'opponent_{index}'

    def _place(self, index: int) -> None:
        target = self._wanted[index] or (PARKING[0] - index, PARKING[1])
        if self._spawned[index] is None:
            return
        if not self._spawned[index]:
            if self._wanted[index] is None:
                return
            spawn = SpawnEntity.Request()
            spawn.entity_factory.name = self._name(index)
            spawn.entity_factory.sdf = self._sdf
            spawn.entity_factory.pose.position.x, spawn.entity_factory.pose.position.y = target
            self._spawned[index] = None
            self._spawn.call_async(spawn).add_done_callback(
                lambda future: self._on_spawned(index, target, future),
            )
            return
        request = SetEntityPose.Request()
        request.entity.name = self._name(index)
        request.entity.type = Entity.MODEL
        request.pose.position.x, request.pose.position.y = target
        self._set_pose.call_async(request)

    def _on_spawned(self, index: int, placed: Tuple[float, float], future: Any) -> None:
        response = future.result()
        self._spawned[index] = bool(response is not None and response.success)
        if not self._spawned[index]:
            self.get_logger().error(f'Gazebo did not create {self._name(index)}')
            return
        self.get_logger().info(f'{self._name(index)} on the table')
        # It may have been moved again while Gazebo was creating it.
        if self._wanted[index] != placed:
            self._place(index)

    def circles(self) -> List[Circle]:
        """Return what the scan plane cuts of the opponents on the table."""
        if self._radius <= 0.0:
            return []
        return [(x, y, self._radius) for x, y in filter(None, self._wanted)]

    def _publish_scan(self) -> None:
        if self._robot is None:
            return
        message = LaserScan()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self._frame
        beams = self._beams
        message.angle_min = beams.angle_min
        message.angle_increment = beams.angle_increment
        message.angle_max = beams.angle_min + (beams.samples - 1) * beams.angle_increment
        message.scan_time = self._scan_time
        message.range_min = beams.range_min
        message.range_max = beams.range_max
        message.ranges = cast(
            compose_pose(self._robot, self._mount), self.circles(), beams, self._draw,
        )
        self._scan_pub.publish(message)


def main() -> None:
    """Run the simulated opponents and LiDAR."""
    rclpy.init()
    node = Opponents()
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

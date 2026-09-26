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

"""Prove the simulated LiDAR sees a mast where it stands, and never the borders."""

import math
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time
from typing import List
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import gazebo_model_pose  # noqa: E402


# A post taller than the scan plane, well inside the table and clear of the
# robot. Its size is arbitrary: this checks geometry, not a rule-book mast.
MAST_RADIUS = 0.04
MAST_HEIGHT = 0.60
MAST_OFFSET = (0.75, 0.40)
# Scans averaged per beam, so a noise-free median replaces a single noisy draw.
SCANS_PER_CHECK = 5
# Scans over which the average rate is measured.
RATE_SCANS = 20
# Median of a few Gaussian draws, plus the mast's curvature within one beam.
RANGE_TOLERANCE = 0.03


class ScanRecorder(Node):
    """Keep every public scan received."""

    def __init__(self) -> None:
        super().__init__('lidar_acceptance')
        self.scans: List[LaserScan] = []
        self.create_subscription(LaserScan, 'scan', self.scans.append, qos_profile_sensor_data)

    def collect(self, count: int, timeout: float = 20.0) -> List[LaserScan]:
        self.scans.clear()
        deadline = time.monotonic() + timeout
        while len(self.scans) < count:
            assert time.monotonic() < deadline, f'received {len(self.scans)}/{count} scans'
            rclpy.spin_once(self, timeout_sec=0.1)
        return list(self.scans)


def _spawn_mast(x: float, y: float) -> None:
    geometry = f'<cylinder><radius>{MAST_RADIUS}</radius><length>{MAST_HEIGHT}</length></cylinder>'
    mast = (
        '<sdf version="1.10"><model name="lidar_mast"><static>true</static>'
        f'<link name="link"><collision name="collision"><geometry>{geometry}</geometry>'
        f'</collision><visual name="visual"><geometry>{geometry}</geometry></visual>'
        '</link></model></sdf>'
    )
    subprocess.run(
        [
            'ros2', 'run', 'ros_gz_sim', 'create', '-world', 'table', '-string', mast,
            '-name', 'lidar_mast', '-x', str(x), '-y', str(y), '-z', str(MAST_HEIGHT / 2.0),
        ],
        check=True, capture_output=True, text=True, timeout=5.0,
    )


def _median_ranges(scans: List[LaserScan]) -> List[float]:
    return [statistics.median(beam) for beam in zip(*(scan.ranges for scan in scans))]


def generate_test_description() -> LaunchDescription:
    """
    Start the supported bringup, headless and with the LiDAR, at the start pose.

    The table is bare: Gazebo's rendered rays point down by half a horizontal
    step (~0.36 deg), which grazes the 320 mm stones' tops 15 mm under the
    plane at range (ADR-041). This test checks the sensor's geometry against a
    known mast, nothing else.
    """
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('galileo_sim_bringup'), 'launch', 'robot.launch.py',
        )),
        launch_arguments={'gui': 'false', 'lidar': 'rendered', 'stones': 'false'}.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


class TestLidar(unittest.TestCase):
    """The public scan has the configured shape and matches the world."""

    def test_scan(self) -> None:
        lidar = load_project_config(*installed_config_paths()).robot.lidar
        rclpy.init()
        recorder = ScanRecorder()
        try:
            scans = recorder.collect(RATE_SCANS)
            first = scans[0]
            samples = int(lidar['samples'])
            self.assertEqual(first.header.frame_id, 'laser')
            self.assertEqual(len(first.ranges), samples)
            self.assertAlmostEqual(first.angle_min, -math.pi, places=5)
            self.assertAlmostEqual(first.angle_increment, 2.0 * math.pi / samples, places=6)
            self.assertAlmostEqual(first.range_min, lidar['range_min'], places=5)
            self.assertAlmostEqual(first.range_max, lidar['range_max'], places=5)
            # Gazebo stamps a scan at the physics step its rendering finished,
            # so single periods jitter by a few steps; the rate must hold on
            # average, which is what a consumer of the real sensor gets too.
            stamps = [s.header.stamp.sec + s.header.stamp.nanosec * 1e-9 for s in scans]
            mean_period = (stamps[-1] - stamps[0]) / (len(stamps) - 1)
            self.assertAlmostEqual(
                mean_period, 1.0 / lidar['scan_rate'], delta=0.25 / lidar['scan_rate'],
            )

            # ADR-007 made observable: on a bare table every beam passes
            # over the borders and over the robot's own chassis.
            seen = [r for r in _median_ranges(scans) if math.isfinite(r) and r <= first.range_max]
            self.assertEqual(seen, [], 'the LiDAR sees something on a bare table')

            robot = gazebo_model_pose()
            cosine, sine = math.cos(robot.theta), math.sin(robot.theta)
            laser_x = robot.x + cosine * lidar['x'] - sine * lidar['y']
            laser_y = robot.y + sine * lidar['x'] + cosine * lidar['y']
            mast_x, mast_y = robot.x + MAST_OFFSET[0], robot.y + MAST_OFFSET[1]
            _spawn_mast(mast_x, mast_y)
            distance = math.hypot(mast_x - laser_x, mast_y - laser_y)
            heading = math.atan2(mast_y - laser_y, mast_x - laser_x) - robot.theta - lidar['yaw']
            bearing = math.atan2(math.sin(heading), math.cos(heading))
            # Wait for scans rendered after the mast appeared.
            deadline = time.monotonic() + 10.0
            while not any(math.isfinite(r) for r in _median_ranges(recorder.collect(1))):
                self.assertLess(time.monotonic(), deadline, 'the mast never appeared')
            # Then measure on scans that all see it: a median over a batch
            # straddling its appearance keeps only the few scans with the mast,
            # and their noise.
            ranges = _median_ranges(recorder.collect(SCANS_PER_CHECK))

            half_width = math.asin(MAST_RADIUS / distance) + first.angle_increment
            hits = {
                index: value for index, value in enumerate(ranges)
                if math.isfinite(value) and value <= first.range_max
            }
            for index in hits:
                angle = first.angle_min + index * first.angle_increment
                offset = math.atan2(math.sin(angle - bearing), math.cos(angle - bearing))
                self.assertLessEqual(
                    abs(offset), half_width,
                    f'beam {index} at {angle:.3f} rad sees something away from the mast '
                    f'expected at {bearing:.3f} rad',
                )
            nearest = round((bearing - first.angle_min) / first.angle_increment) % samples
            self.assertIn(nearest, hits, f'the beam facing the mast ({nearest}) saw nothing')
            self.assertAlmostEqual(
                hits[nearest], distance - MAST_RADIUS, delta=RANGE_TOLERANCE,
            )
        finally:
            recorder.destroy_node()
            rclpy.shutdown()

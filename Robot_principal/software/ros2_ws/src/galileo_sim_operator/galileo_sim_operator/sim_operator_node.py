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

"""Simulation-only operator hands: reset the robot near its corner, stand the Graal."""

from __future__ import annotations

from dataclasses import replace
import math
import random
import subprocess
import threading
from typing import Any, Dict

from galileo_config.geometry import is_finite_pose, Pose
from galileo_interfaces.msg import HalStatus, LoadState, MatchState
from galileo_interfaces.srv import SimPlaceRobot
from galileo_sim_operator.placement import (
    create_request, hand_placement, parse_stones, placement_request, set_pose_vector_request,
    StonePlacement,
)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


SIDES = {0: 'yellow', 1: 'blue'}
# The Graal's model in the world, the one the pawls system catches.
GRAIL_MODEL = 'grail'
TELEPORT_TIMEOUT = 3.0


class SimOperator(Node):
    """Serve sim/place_robot: what the operator's hands do on the real table."""

    def __init__(self) -> None:
        super().__init__('sim_operator')
        read_only = ParameterDescriptor(read_only=True)
        self.declare_parameter('world', 'table', read_only)
        self.declare_parameter('model', 'galileo', read_only)
        self.declare_parameter('seed', '', read_only)
        # One 'name x y z roll pitch yaw' line per stone the world stood,
        # empty when the table has none.
        self.declare_parameter('stones', '', read_only)
        # The team's Graal on its pallet, an SDF model the operator stands in
        # the throne room once the match is armed; empty when it stays out.
        self.declare_parameter('grail', '', read_only)
        # Where the Graal stands for each colour, one 'side x y z roll pitch
        # yaw' line each; empty when the table has no Graal.
        self.declare_parameter('grail_placements', '', read_only)
        # The colour the Graal stands for when the world or the match first
        # stands it.
        self.declare_parameter('start_side', 'yellow', read_only)
        for name in ('envelope.position_bound', 'envelope.heading_bound'):
            self.declare_parameter(name, 0.0, read_only)
        for side in SIDES.values():
            for axis in ('x', 'y', 'theta'):
                self.declare_parameter(f'{side}.placement.{axis}', math.nan, read_only)

        self._world = str(self.get_parameter('world').value)
        self._model = str(self.get_parameter('model').value)
        self._position_bound = float(self.get_parameter('envelope.position_bound').value)
        self._heading_bound = float(self.get_parameter('envelope.heading_bound').value)
        if not all(
            math.isfinite(bound) and bound >= 0.0
            for bound in (self._position_bound, self._heading_bound)
        ):
            raise ValueError('placement envelope must be finite and non-negative')
        self._nominal: Dict[int, Pose] = {}
        for constant, side in SIDES.items():
            pose = Pose(*(
                float(self.get_parameter(f'{side}.placement.{axis}').value)
                for axis in ('x', 'y', 'theta')
            ))
            if not is_finite_pose(pose):
                raise ValueError(f'{side} corner placement must be finite')
            self._nominal[constant] = pose
        self._stones = parse_stones(str(self.get_parameter('stones').value))
        self._draw = random.Random(str(self.get_parameter('seed').value) or None)
        self._grail = str(self.get_parameter('grail').value)
        sides = {name: constant for constant, name in SIDES.items()}
        self._grail_at: Dict[int, StonePlacement] = {}
        for placement in parse_stones(str(self.get_parameter('grail_placements').value)):
            if placement.name not in sides:
                raise ValueError(f'unknown Graal side {placement.name!r}')
            self._grail_at[sides[placement.name]] = placement
        start_side = str(self.get_parameter('start_side').value)
        if start_side not in sides:
            raise ValueError(f'unknown start side {start_side!r}')
        # The colour the Graal stands for, and whether it is in the world:
        # from the start, or once the first match is armed.
        self._grail_side = sides[start_side]
        self._grail_in_world = bool(self._grail_at) and not self._grail
        self._lock = threading.Lock()
        self._status: Any = None
        self._load: Any = None
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(HalStatus, 'hal/status', self._on_status, state_qos)
        self.create_subscription(LoadState, 'robot/load', self._on_load, state_qos)
        self.create_service(SimPlaceRobot, 'sim/place_robot', self._on_place)
        if self._grail or self._grail_at:
            self.create_subscription(MatchState, 'match/state', self._on_match, state_qos)

    def _on_status(self, message: HalStatus) -> None:
        with self._lock:
            self._status = message

    def _on_load(self, message: LoadState) -> None:
        with self._lock:
            self._load = message

    def _on_match(self, message: MatchState) -> None:
        # Once: the Graal stands for the colour of the match being armed; the
        # operator's hands put it back with the robot afterwards.
        if message.state != MatchState.ARMED or not self._grail:
            return
        sdf, self._grail = self._grail, ''
        problem = _gz_service('create', 'gz.msgs.EntityFactory', create_request(sdf), self._world)
        if problem:
            self.get_logger().error(f'The Graal could not be stood: {problem}')
            return
        self._grail_in_world = True
        self.get_logger().info('Match armed: the Graal stands in the throne room')
        side = int(message.side)
        if side != self._grail_side and side in self._grail_at:
            problem = _gz_service('set_pose', 'gz.msgs.Pose', self._grail_request(side),
                                  self._world)
            if problem:
                self.get_logger().error(f'The Graal could not be moved: {problem}')
            else:
                self._grail_side = side

    def _grail_request(self, side: int) -> str:
        return placement_request(replace(self._grail_at[side], name=GRAIL_MODEL))

    def _on_place(self, request: Any, response: Any) -> Any:
        response.success = False
        with self._lock:
            status = self._status
            load = self._load
        if int(request.side) not in self._nominal:
            response.detail = 'unknown side'
            return response
        # Nobody lifts a robot that is driving, nor one a manoeuvre owns
        # between two of its motions.
        if status is None or status.motion_active or status.lease_id:
            response.detail = 'the robot is moving or owned by a manoeuvre'
            return response
        # A held stone is welded to the plate: standing it back on the table
        # would tear it from the suction joint. The operator releases first.
        if self._stones and (load is None or load.state != LoadState.EMPTY):
            response.detail = 'the robot may hold a stone: release the pumps first'
            return response
        pose = hand_placement(
            self._nominal[int(request.side)],
            self._position_bound, self._heading_bound, self._draw,
        )
        # The Graal comes off the robot's pawls and stands back in the throne
        # room of the colour played (ADR-060), in the robot's very step.
        others = list(self._stones)
        grail = self._grail_in_world and int(request.side) in self._grail_at
        if grail:
            problem = _gz_call(f'/model/{self._model}/pawls/release', 'gz.msgs.Empty', '')
            if problem:
                response.detail = f'the Graal could not be taken off the robot: {problem}'
                return response
            others.append(replace(self._grail_at[int(request.side)], name=GRAIL_MODEL))
        problem = _gz_service(
            'set_pose_vector', 'gz.msgs.Pose_V',
            set_pose_vector_request(self._model, pose, others), self._world,
        )
        if problem:
            response.detail = f'Gazebo refused the teleport: {problem}'
            return response
        response.success = True
        if grail:
            self._grail_side = int(request.side)
        response.detail = f'robot placed near the {SIDES[int(request.side)]} corner' + (
            f', {len(self._stones)} stones back at their initial places'
            if self._stones else ''
        ) + (', the Graal back in its throne room' if grail else '')
        response.pose.x, response.pose.y, response.pose.theta = pose.x, pose.y, pose.theta
        self.get_logger().info(
            f'Robot placed at x={pose.x:.3f} y={pose.y:.3f} theta={pose.theta:.3f}'
        )
        return response


def _gz_service(service: str, request_type: str, request: str, world: str) -> str:
    """Call a Gazebo world service; return why it failed, or nothing."""
    return _gz_call(f'/world/{world}/{service}', request_type, request)


def _gz_call(service: str, request_type: str, request: str) -> str:
    """Call a Gazebo service answering a gz.msgs.Boolean; return why it failed, or nothing."""
    try:
        completed = subprocess.run(
            [
                'gz', 'service', '-s', service,
                '--reqtype', request_type, '--reptype', 'gz.msgs.Boolean',
                '--timeout', str(int(TELEPORT_TIMEOUT * 1000)),
                '--req', request,
            ],
            capture_output=True, text=True, timeout=TELEPORT_TIMEOUT + 1.0,
            check=False,
        )
    except (OSError, subprocess.SubprocessError) as error:
        return str(error)
    if completed.returncode != 0 or 'true' not in completed.stdout:
        return f'{completed.stdout.strip()} {completed.stderr.strip()}'.strip() or 'no answer'
    return ''


def main() -> None:
    """Serve the simulated operator's hands."""
    rclpy.init()
    node = SimOperator()
    # A teleport blocks this single thread for at most its timeout; the other
    # callbacks keep the latest HAL status and load, which nothing reads meanwhile.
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

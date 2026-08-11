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

"""Backend-neutral executable contract for every Galileo HAL implementation."""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Mapping, Optional, Tuple

from galileo_interfaces.action import GoToPose, Rotate, Translate
from galileo_interfaces.msg import HalStatus, MotionOutcome
from galileo_interfaces.srv import EmergencyStop
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


PoseTuple = Tuple[float, float, float]


# This probe deliberately re-derives planar pose maths instead of importing the
# backend under test: it must stay a black-box observer usable unchanged against
# the future CAN and HIL backends. test_contract_math.py pins these helpers to
# galileo_config.geometry so the two conventions cannot drift apart.
def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _yaw(quaternion: Any) -> float:
    return math.atan2(
        2.0 * (
            quaternion.w * quaternion.z
            + quaternion.x * quaternion.y
        ),
        1.0 - 2.0 * (quaternion.y**2 + quaternion.z**2),
    )


def _compose(parent_from_child: PoseTuple, child_from_body: PoseTuple) -> PoseTuple:
    cosine = math.cos(parent_from_child[2])
    sine = math.sin(parent_from_child[2])
    return (
        parent_from_child[0]
        + cosine * child_from_body[0]
        - sine * child_from_body[1],
        parent_from_child[1]
        + sine * child_from_body[0]
        + cosine * child_from_body[1],
        _normalize_angle(parent_from_child[2] + child_from_body[2]),
    )


class ContractProbe(Node):
    """Observe and invoke only interfaces that every HAL must provide."""

    def __init__(self) -> None:
        super().__init__('hal_contract_probe')
        self.odom_pose: Optional[PoseTuple] = None
        self.map_from_odom: Optional[PoseTuple] = None
        self.pose: Optional[PoseTuple] = None
        self.odom_frames_valid = False
        self.status: Optional[HalStatus] = None
        self.estop_state: Optional[bool] = None

        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(TFMessage, '/tf', self._on_tf, 10)
        self.create_subscription(HalStatus, '/hal/status', self._on_status, state_qos)
        self.create_subscription(
            Bool,
            '/emergency_stop/active',
            self._on_estop_state,
            state_qos,
        )
        self.goto = ActionClient(self, GoToPose, '/motion/go_to_pose')
        self.rotate = ActionClient(self, Rotate, '/motion/rotate')
        self.translate = ActionClient(self, Translate, '/motion/translate')
        self.estop = self.create_client(EmergencyStop, '/emergency_stop')

    def _on_odom(self, message: Odometry) -> None:
        self.odom_frames_valid = (
            message.header.frame_id == 'odom'
            and message.child_frame_id == 'base_footprint'
        )
        self.odom_pose = (
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
            _yaw(message.pose.pose.orientation),
        )
        self._update_map_pose()

    def _on_tf(self, message: TFMessage) -> None:
        for transform in message.transforms:
            if (
                transform.header.frame_id == 'map'
                and transform.child_frame_id == 'odom'
            ):
                self.map_from_odom = (
                    float(transform.transform.translation.x),
                    float(transform.transform.translation.y),
                    _yaw(transform.transform.rotation),
                )
        self._update_map_pose()

    def _update_map_pose(self) -> None:
        if self.map_from_odom is not None and self.odom_pose is not None:
            self.pose = _compose(self.map_from_odom, self.odom_pose)

    def _on_status(self, message: HalStatus) -> None:
        self.status = message

    def _on_estop_state(self, message: Bool) -> None:
        self.estop_state = bool(message.data)

    def wait_for(
        self,
        predicate: Callable[[], bool],
        timeout: float,
        label: str,
    ) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return
        raise AssertionError(f'timed out waiting for {label}')

    def call_estop(self, engage: bool) -> None:
        assert self.estop.wait_for_service(timeout_sec=5.0)
        request = EmergencyStop.Request()
        request.engage = engage
        future = self.estop.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        response = future.result()
        assert response is not None
        assert bool(response.active) is engage


def wait_goal(node: Node, future: Any, timeout: float = 2.0) -> Any:
    """Wait for an action future with a monotonic wall-time budget."""
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    assert future.done()
    return future.result()


def _angle_error(actual: float, expected: float) -> float:
    return _normalize_angle(actual - expected)


def run_hal_contract(
    probe: ContractProbe,
    configured_start: Mapping[str, float],
) -> None:
    """Run the public contract unchanged against simulation or future CAN/HIL."""
    probe.wait_for(lambda: probe.pose is not None, 10.0, 'REP-105 initial pose')
    assert probe.pose is not None
    assert probe.odom_frames_valid
    assert math.hypot(
        probe.pose[0] - configured_start['x'],
        probe.pose[1] - configured_start['y'],
    ) <= 0.02
    assert abs(_angle_error(probe.pose[2], configured_start['theta'])) <= 0.03

    for client in (probe.goto, probe.rotate, probe.translate):
        assert client.wait_for_server(timeout_sec=5.0)
    probe.wait_for(
        lambda: probe.status is not None
        and probe.status.state == HalStatus.READY,
        2.0,
        'transient-local READY status',
    )
    assert probe.status is not None and probe.status.backend
    probe.wait_for(
        lambda: probe.estop_state is False,
        2.0,
        'transient-local e-stop state',
    )

    actions = dict(probe.get_action_names_and_types())
    services = dict(probe.get_service_names_and_types())
    topics = dict(probe.get_topic_names_and_types())
    assert {
        name for name in actions if name.startswith('/motion/')
    } == {
        '/motion/go_to_pose',
        '/motion/rotate',
        '/motion/translate',
    }
    assert '/cmd_vel' not in topics
    assert '/motion/recalibrate' not in actions
    assert not any(
        'Recalibrate' in type_name
        for types in actions.values()
        for type_name in types
    )
    assert not any(
        endpoint in type_name
        for types in services.values()
        for type_name in types
        for endpoint in ('SetActuator', 'SetLeds')
    )

    goto_goal = GoToPose.Goal()
    goto_goal.target.x = configured_start['x'] + 0.25 * math.cos(
        configured_start['theta']
    )
    goto_goal.target.y = configured_start['y'] + 0.25 * math.sin(
        configured_start['theta']
    )
    goto_goal.target.theta = configured_start['theta']
    goto_handle = wait_goal(probe, probe.goto.send_goal_async(goto_goal))
    assert goto_handle.accepted
    goto_result = wait_goal(
        probe,
        goto_handle.get_result_async(),
        timeout=16.0,
    ).result
    assert goto_result.outcome.code == MotionOutcome.SUCCEEDED, (
        goto_result.outcome.detail
    )
    probe.wait_for(lambda: probe.pose is not None, 1.0, 'GoToPose final pose')
    assert probe.pose is not None
    assert math.hypot(
        probe.pose[0] - goto_goal.target.x,
        probe.pose[1] - goto_goal.target.y,
    ) <= 0.03
    assert abs(
        _angle_error(probe.pose[2], goto_goal.target.theta)
    ) <= 0.05

    rotate_start = probe.pose
    assert rotate_start is not None
    rotate_goal = Rotate.Goal()
    rotate_goal.angle = 0.30
    rotate_handle = wait_goal(probe, probe.rotate.send_goal_async(rotate_goal))
    assert rotate_handle.accepted
    rotate_result = wait_goal(
        probe,
        rotate_handle.get_result_async(),
        timeout=6.0,
    ).result
    assert rotate_result.outcome.code == MotionOutcome.SUCCEEDED, (
        rotate_result.outcome.detail
    )
    probe.wait_for(lambda: probe.pose is not None, 1.0, 'rotation final pose')
    assert probe.pose is not None
    assert abs(
        _angle_error(probe.pose[2], rotate_start[2] + rotate_goal.angle)
    ) <= 0.05

    restore_goal = Rotate.Goal()
    restore_goal.angle = -0.30
    restore_handle = wait_goal(probe, probe.rotate.send_goal_async(restore_goal))
    assert restore_handle.accepted
    restore_result = wait_goal(
        probe,
        restore_handle.get_result_async(),
        timeout=6.0,
    ).result
    assert restore_result.outcome.code == MotionOutcome.SUCCEEDED, (
        restore_result.outcome.detail
    )

    before_reverse = probe.pose
    assert before_reverse is not None
    reverse_goal = Translate.Goal()
    reverse_goal.distance = -0.05
    reverse_handle = wait_goal(probe, probe.translate.send_goal_async(reverse_goal))
    assert reverse_handle.accepted
    reverse_result = wait_goal(
        probe,
        reverse_handle.get_result_async(),
        timeout=11.0,
    ).result
    assert reverse_result.outcome.code == MotionOutcome.SUCCEEDED, (
        reverse_result.outcome.detail
    )
    probe.wait_for(lambda: probe.pose is not None, 1.0, 'reverse final pose')
    assert probe.pose is not None
    reverse_progress = (
        (probe.pose[0] - before_reverse[0]) * math.cos(before_reverse[2])
        + (probe.pose[1] - before_reverse[1]) * math.sin(before_reverse[2])
    )
    assert reverse_progress < 0.0
    assert abs(_angle_error(probe.pose[2], before_reverse[2])) <= 0.1

    cancel_goal = Translate.Goal()
    cancel_goal.distance = 0.30
    cancel_handle = wait_goal(probe, probe.translate.send_goal_async(cancel_goal))
    assert cancel_handle.accepted
    time.sleep(0.1)
    cancel_response = wait_goal(probe, cancel_handle.cancel_goal_async())
    assert cancel_response.goals_canceling
    canceled_result = wait_goal(
        probe,
        cancel_handle.get_result_async(),
        timeout=2.0,
    ).result
    assert canceled_result.outcome.code == MotionOutcome.CANCELED

    long_goal = GoToPose.Goal()
    assert probe.pose is not None
    long_goal.target.x = probe.pose[0] + 1.0 * math.cos(probe.pose[2])
    long_goal.target.y = probe.pose[1] + 1.0 * math.sin(probe.pose[2])
    long_goal.target.theta = probe.pose[2]
    long_handle = wait_goal(probe, probe.goto.send_goal_async(long_goal))
    assert long_handle.accepted

    concurrent = Rotate.Goal()
    concurrent.angle = 0.2
    concurrent_handle = wait_goal(probe, probe.rotate.send_goal_async(concurrent))
    assert not concurrent_handle.accepted

    time.sleep(0.2)
    probe.call_estop(True)
    stopped_result = wait_goal(
        probe,
        long_handle.get_result_async(),
        timeout=2.0,
    ).result
    assert stopped_result.outcome.code == MotionOutcome.ESTOPPED
    probe.wait_for(
        lambda: probe.status is not None
        and probe.status.state == HalStatus.ESTOPPED,
        1.0,
        'ESTOPPED HAL status',
    )
    stopped_pose = probe.pose
    time.sleep(0.25)
    rclpy.spin_once(probe, timeout_sec=0.05)
    assert stopped_pose is not None and probe.pose is not None
    assert math.hypot(
        probe.pose[0] - stopped_pose[0],
        probe.pose[1] - stopped_pose[1],
    ) <= 0.02
    probe.call_estop(False)

    invalid_goal = GoToPose.Goal()
    invalid_goal.target.x = 0.0
    invalid_goal.target.y = 0.0
    invalid_goal.target.theta = 0.0
    invalid_handle = wait_goal(probe, probe.goto.send_goal_async(invalid_goal))
    assert not invalid_handle.accepted

    nonfinite_goal = Rotate.Goal()
    nonfinite_goal.angle = math.nan
    nonfinite_handle = wait_goal(
        probe,
        probe.rotate.send_goal_async(nonfinite_goal),
    )
    assert not nonfinite_handle.accepted

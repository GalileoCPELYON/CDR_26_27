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

from dataclasses import dataclass
import math
import time
from typing import Any, Callable, Mapping, Optional, Tuple

from galileo_interfaces.action import GoToPose, Recalibrate, Rotate, Translate
from galileo_interfaces.msg import HalStatus, LocalizationState, MotionOutcome
from galileo_interfaces.srv import EmergencyStop, InitializePose, MotionLease
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


PoseTuple = Tuple[float, float, float]
WallContactTuple = Tuple[int, float, float]

# Travel used to leave the wall once a recalibration has been measured, so the
# contract hands the robot back with room to move.
RECALIBRATION_BACKOFF = 0.20
# Residual left by the chassis settling against the wall between the correction
# and the next published sample. It is not correction error: the correction
# itself sets the nominal pose only; sensorless evidence retains uncertainty.
CONTACT_SETTLING = 0.005
CONTACT_SETTLING_ANGLE = 0.02
# Envelope the contract declares with the current estimate. The robot stands
# still meanwhile, so the published envelope may only have grown by drift over
# the reply delay.
DECLARED_POSITION_BOUND = 0.02
DECLARED_HEADING_BOUND = 0.05
DECLARATION_SETTLING = 0.005


@dataclass(frozen=True)
class RecalibrationMeasurement:
    """Table error on what the contact pins, measured before and after it."""

    position_before: float
    position_after: float
    heading_before: float
    heading_after: float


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


# The wall geometry is re-derived here for the same reason as the pose maths
# above: the probe states what a flush contact must produce from the published
# table dimensions alone, instead of trusting the backend's own definition.
# test_contract_math.py pins it to galileo_config.walls.
def _wall_contact(
    wall: int,
    geometry: Mapping[str, float],
) -> WallContactTuple:
    # The robot docks with its rear face, its back to the wall (ADR-065).
    offset = geometry['dock_offset']
    if wall == Recalibrate.Goal.WALL_WEST:
        return 0, offset, 0.0
    if wall == Recalibrate.Goal.WALL_EAST:
        return 0, geometry['length_x'] - offset, math.pi
    if wall == Recalibrate.Goal.WALL_SOUTH:
        return 1, offset, math.pi / 2.0
    if wall == Recalibrate.Goal.WALL_NORTH:
        return 1, geometry['width_y'] - offset, -math.pi / 2.0
    raise AssertionError(f'unknown wall constant: {wall}')


def _remaining_approach(
    pose: PoseTuple,
    contact: WallContactTuple,
) -> float:
    axis, coordinate, heading = contact
    # Backing towards the wall: opposite the heading in contact.
    direction = -math.cos(heading) if axis == 0 else -math.sin(heading)
    return max(0.0, (coordinate - pose[axis]) * direction)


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


def _inverse(pose: PoseTuple) -> PoseTuple:
    cosine = math.cos(pose[2])
    sine = math.sin(pose[2])
    return (
        -cosine * pose[0] - sine * pose[1],
        sine * pose[0] - cosine * pose[1],
        _normalize_angle(-pose[2]),
    )


class ContractProbe(Node):
    """Observe and invoke only interfaces that every HAL must provide."""

    def __init__(self, namespace: str = '') -> None:
        super().__init__('hal_contract_probe', namespace=namespace)
        normalized = namespace.strip('/')
        self.frame_prefix = normalized + '/' if normalized else ''
        self.odom_pose: Optional[PoseTuple] = None
        self.map_from_odom: Optional[PoseTuple] = None
        self.pose: Optional[PoseTuple] = None
        self.localization: Optional[LocalizationState] = None
        self.odom_frames_valid = False
        self.status: Optional[HalStatus] = None
        self.estop_state: Optional[bool] = None

        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            LocalizationState, 'localization/state', self._on_localization, state_qos,
        )
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(TFMessage, 'tf', self._on_tf, 10)
        self.create_subscription(HalStatus, 'hal/status', self._on_status, state_qos)
        self.create_subscription(
            Bool,
            'emergency_stop/active',
            self._on_estop_state,
            state_qos,
        )
        self.goto = ActionClient(self, GoToPose, 'motion/go_to_pose')
        self.rotate = ActionClient(self, Rotate, 'motion/rotate')
        self.translate = ActionClient(self, Translate, 'motion/translate')
        self.recalibrate = ActionClient(
            self,
            Recalibrate,
            'motion/recalibrate',
        )
        self.estop = self.create_client(EmergencyStop, 'emergency_stop')
        self.lease = self.create_client(MotionLease, 'motion/lease')
        self.initialize = self.create_client(InitializePose, 'localization/initialize')

    def _on_odom(self, message: Odometry) -> None:
        self.odom_frames_valid = (
            message.header.frame_id == self.frame_prefix + 'odom'
            and message.child_frame_id == self.frame_prefix + 'base_footprint'
        )
        self.odom_pose = (
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
            _yaw(message.pose.pose.orientation),
        )

    def _on_tf(self, message: TFMessage) -> None:
        for transform in message.transforms:
            if (
                transform.header.frame_id == self.frame_prefix + 'map'
                and transform.child_frame_id == self.frame_prefix + 'odom'
            ):
                self.map_from_odom = (
                    float(transform.transform.translation.x),
                    float(transform.transform.translation.y),
                    _yaw(transform.transform.rotation),
                )

    def _on_localization(self, message: LocalizationState) -> None:
        self.localization = message
        self.pose = (message.pose.x, message.pose.y, message.pose.theta)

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

    def fully_qualified(self, relative_name: str) -> str:
        """Return the graph name used by this probe's namespace."""
        namespace = self.get_namespace().rstrip('/')
        return f'{namespace}/{relative_name}' if namespace else f'/{relative_name}'


def _state_version(message: Optional[LocalizationState]) -> Tuple[str, int, float]:
    if message is None:
        return '', -1, -math.inf
    stamp = float(message.stamp.sec) + float(message.stamp.nanosec) * 1e-9
    return message.session_id, int(message.correction_revision), stamp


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
    geometry: Mapping[str, float],
    resolution: Tuple[float, float] = (0.0, 0.0),
) -> RecalibrationMeasurement:
    """
    Run the public contract unchanged against simulation, CAN or HIL.

    ``resolution`` is the finest position and heading the backend publishes:
    a CAN backend quantizes the pose on the wire (ADR-048), so a contact
    correction can only be judged that finely.
    """
    _run_motion_contract(probe, configured_start)
    return _run_recalibration_contract(probe, configured_start, geometry, resolution)


def _check_rep105_chain(probe: ContractProbe) -> None:
    """Check, at rest, that map→odom and odom agree with the public pose (ADR-012)."""
    probe.wait_for(
        lambda: probe.map_from_odom is not None and probe.odom_pose is not None,
        5.0, 'map→odom on tf and an odom pose',
    )
    assert probe.map_from_odom is not None and probe.odom_pose is not None
    assert probe.localization is not None and probe.pose is not None
    declared = probe.localization.map_from_odom
    assert math.hypot(probe.map_from_odom[0] - declared.x,
                      probe.map_from_odom[1] - declared.y) <= 0.01
    assert abs(_angle_error(probe.map_from_odom[2], declared.theta)) <= 0.01
    chained = _compose(probe.map_from_odom, probe.odom_pose)
    assert math.hypot(chained[0] - probe.pose[0], chained[1] - probe.pose[1]) <= 0.01
    assert abs(_angle_error(chained[2], probe.pose[2])) <= 0.01


def _run_motion_contract(
    probe: ContractProbe,
    configured_start: Mapping[str, float],
) -> None:
    """Run the contract up to, and without, the wall contact."""
    probe.wait_for(
        lambda: probe.pose is not None and probe.odom_frames_valid,
        10.0, 'localization and REP-105 odometry',
    )
    assert probe.pose is not None
    assert probe.odom_frames_valid
    assert math.hypot(
        probe.pose[0] - configured_start['x'],
        probe.pose[1] - configured_start['y'],
    ) <= 0.02
    assert abs(_angle_error(probe.pose[2], configured_start['theta'])) <= 0.03
    _check_rep105_chain(probe)

    for client in (
        probe.goto,
        probe.rotate,
        probe.translate,
        probe.recalibrate,
    ):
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
    motion_prefix = probe.fully_qualified('motion/')
    assert {
        name for name in actions if name.startswith(motion_prefix)
    } == {
        probe.fully_qualified('motion/go_to_pose'),
        probe.fully_qualified('motion/rotate'),
        probe.fully_qualified('motion/translate'),
        probe.fully_qualified('motion/recalibrate'),
    }
    assert probe.fully_qualified('cmd_vel') not in topics
    assert probe.fully_qualified('emergency_stop') in services
    assert probe.fully_qualified('motion/lease') in services
    assert probe.fully_qualified('motion/permit') in services
    assert probe.fully_qualified('localization/initialize') in services

    assert probe.lease.wait_for_service(timeout_sec=5.0)
    acquire = MotionLease.Request()
    acquire.operation = MotionLease.Request.ACQUIRE
    acquire.session_id = probe.status.session_id
    acquire.duration = min(0.5, MotionLease.Request.MAX_DURATION)
    grant = wait_goal(probe, probe.lease.call_async(acquire))
    assert grant.accepted and grant.lease_id
    unowned = Rotate.Goal()
    unowned.angle = 0.1
    assert not wait_goal(probe, probe.rotate.send_goal_async(unowned)).accepted
    assert probe.initialize.wait_for_service(timeout_sec=5.0)
    assert probe.localization is not None
    foreign_declaration = _declaration(probe.localization)
    assert not wait_goal(probe, probe.initialize.call_async(foreign_declaration)).accepted
    query = MotionLease.Request()
    query.operation = MotionLease.Request.QUERY
    query.session_id = grant.session_id
    query.lease_id = grant.lease_id
    current = wait_goal(probe, probe.lease.call_async(query))
    assert current.accepted and current.lease_id == grant.lease_id
    release = MotionLease.Request()
    release.operation = MotionLease.Request.RELEASE
    release.session_id = grant.session_id
    release.lease_id = grant.lease_id
    assert wait_goal(probe, probe.lease.call_async(release)).accepted
    _run_pose_declaration_contract(probe)

    goto_goal = GoToPose.Goal()
    goto_goal.target.x = configured_start['x'] + 0.25 * math.cos(
        configured_start['theta']
    )
    goto_goal.target.y = configured_start['y'] + 0.25 * math.sin(
        configured_start['theta']
    )
    goto_goal.target.theta = configured_start['theta']
    goto_version = _state_version(probe.localization)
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
    probe.wait_for(
        lambda: _state_version(probe.localization) > goto_version,
        1.0, 'fresh GoToPose final pose',
    )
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
    rotate_version = _state_version(probe.localization)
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
    probe.wait_for(
        lambda: _state_version(probe.localization) > rotate_version,
        1.0, 'fresh rotation final pose',
    )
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
    reverse_version = _state_version(probe.localization)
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
    probe.wait_for(
        lambda: _state_version(probe.localization) > reverse_version,
        1.0, 'fresh reverse final pose',
    )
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


def _declaration(state: LocalizationState) -> InitializePose.Request:
    """Build a declaration of the current estimate, which moves nothing."""
    request = InitializePose.Request()
    request.session_id = state.session_id
    request.pose.x = state.pose.x
    request.pose.y = state.pose.y
    request.pose.theta = state.pose.theta
    request.error_bound_x = DECLARED_POSITION_BOUND
    request.error_bound_y = DECLARED_POSITION_BOUND
    request.error_bound_theta = DECLARED_HEADING_BOUND
    return request


def _run_pose_declaration_contract(probe: ContractProbe) -> None:
    """Check that a declared pose is published with the declared envelope."""
    state = probe.localization
    assert state is not None
    off_table = _declaration(state)
    off_table.pose.x = -1.0
    assert not wait_goal(probe, probe.initialize.call_async(off_table)).accepted
    invalid_bounds = _declaration(state)
    invalid_bounds.error_bound_theta = math.nan
    assert not wait_goal(probe, probe.initialize.call_async(invalid_bounds)).accepted

    # Re-declaring the current estimate keeps the rest of the contract on the
    # geometry, and on the drift, it would otherwise have seen.
    request = _declaration(state)
    reply = wait_goal(probe, probe.initialize.call_async(request))
    assert reply.accepted, reply.detail
    assert reply.session_id == state.session_id
    assert reply.correction_revision > state.correction_revision
    probe.wait_for(
        lambda: probe.localization is not None
        and probe.localization.correction_revision >= reply.correction_revision,
        1.0, 'published pose declaration',
    )
    declared = probe.localization
    assert declared is not None
    assert math.hypot(
        declared.pose.x - request.pose.x, declared.pose.y - request.pose.y,
    ) <= DECLARATION_SETTLING
    assert abs(_angle_error(declared.pose.theta, request.pose.theta)) <= DECLARATION_SETTLING
    for published, requested in (
        (declared.error_bound_x, DECLARED_POSITION_BOUND),
        (declared.error_bound_y, DECLARED_POSITION_BOUND),
        (declared.error_bound_theta, DECLARED_HEADING_BOUND),
    ):
        assert requested <= published <= requested + DECLARATION_SETTLING, declared
    assert declared.contact_evidence == LocalizationState.CONTACT_NONE


def _run_recalibration_contract(
    probe: ContractProbe,
    configured_start: Mapping[str, float],
    geometry: Mapping[str, float],
    resolution: Tuple[float, float],
) -> RecalibrationMeasurement:
    """Prove a wall contact bounds the drift it is the only cure for."""
    start_pose = probe.pose
    assert start_pose is not None
    walls = (
        Recalibrate.Goal.WALL_NORTH,
        Recalibrate.Goal.WALL_SOUTH,
        Recalibrate.Goal.WALL_EAST,
        Recalibrate.Goal.WALL_WEST,
    )
    # A wall the backend cannot dock against within its own budget must be
    # refused, never attempted as a blind push across the table.
    far_wall = max(
        walls,
        key=lambda candidate: _remaining_approach(
            start_pose,
            _wall_contact(candidate, geometry),
        ),
    )
    far_goal = Recalibrate.Goal()
    far_goal.wall = far_wall
    far_handle = wait_goal(probe, probe.recalibrate.send_goal_async(far_goal))
    assert not far_handle.accepted

    unknown_goal = Recalibrate.Goal()
    unknown_goal.wall = 200
    unknown_handle = wait_goal(
        probe,
        probe.recalibrate.send_goal_async(unknown_goal),
    )
    assert not unknown_handle.accepted

    # The closest edge, so the contract holds wherever a colour starts. The
    # starting pose is configured inside a docking span of that edge.
    wall = min(
        walls,
        key=lambda candidate: _remaining_approach(
            start_pose,
            _wall_contact(candidate, geometry),
        ),
    )
    axis, coordinate, heading = _wall_contact(wall, geometry)
    state_before = probe.localization
    assert state_before is not None
    correction_before = (
        state_before.map_from_odom.x,
        state_before.map_from_odom.y,
        state_before.map_from_odom.theta,
    )
    revision_before = state_before.correction_revision

    goal = Recalibrate.Goal()
    goal.wall = wall
    handle = wait_goal(probe, probe.recalibrate.send_goal_async(goal))
    assert handle.accepted
    result = wait_goal(probe, handle.get_result_async(), timeout=30.0).result
    # Measured by the rear switches, or inferred when they stay silent
    # (ADR-065); the published evidence says which.
    assert result.outcome.code in (
        MotionOutcome.CONTACT_CONFIRMED, MotionOutcome.CONTACT_INFERRED,
    ), result.outcome.detail
    evidence = (
        LocalizationState.CONTACT_CONFIRMED
        if result.outcome.code == MotionOutcome.CONTACT_CONFIRMED
        else LocalizationState.CONTACT_INFERRED
    )
    if evidence == LocalizationState.CONTACT_CONFIRMED:
        # The switches trigger before the rear face is flush: the robot
        # stands that much further into the table, its heading's way.
        reach = geometry['trigger_reach']
        coordinate += reach * (math.cos(heading) if axis == 0 else math.sin(heading))

    probe.wait_for(
        lambda: probe.localization is not None
        and probe.localization.correction_revision > revision_before,
        1.0,
        'coherent published table correction',
    )
    state_after = probe.localization
    assert state_after is not None
    assert state_after.contact_evidence == evidence, state_after
    correction_after = (
        state_after.map_from_odom.x,
        state_after.map_from_odom.y,
        state_after.map_from_odom.theta,
    )
    believed_after = (
        state_after.pose.x,
        state_after.pose.y,
        state_after.pose.theta,
    )
    # LocalizationState snapshots correction and pose under one backend lock.
    # Deriving odom -> base from that same snapshot avoids pairing an old TF
    # message with a newer odometry sample at the correction boundary.
    odom_from_base = _compose(_inverse(correction_after), believed_after)
    believed_before = _compose(correction_before, odom_from_base)
    measurement = RecalibrationMeasurement(
        position_before=abs(believed_before[axis] - coordinate),
        position_after=abs(believed_after[axis] - coordinate),
        heading_before=abs(_angle_error(believed_before[2], heading)),
        heading_after=abs(_angle_error(believed_after[2], heading)),
    )
    assert measurement.position_after <= CONTACT_SETTLING, measurement
    assert measurement.heading_after <= CONTACT_SETTLING_ANGLE, measurement
    # A recalibration may never leave the estimate worse than it found it,
    # as finely as the backend publishes it.
    assert measurement.position_after <= measurement.position_before + resolution[0], measurement
    assert measurement.heading_after <= measurement.heading_before + resolution[1], measurement

    _leave_the_wall(probe, configured_start)
    return measurement


def _leave_the_wall(
    probe: ContractProbe,
    configured_start: Mapping[str, float],
) -> None:
    """Drive off the edge and restore the configured heading."""
    # The rear face docked (ADR-065): leaving the edge is driving forward.
    backoff = Translate.Goal()
    backoff.distance = RECALIBRATION_BACKOFF
    backoff_handle = wait_goal(probe, probe.translate.send_goal_async(backoff))
    assert backoff_handle.accepted
    backoff_result = wait_goal(
        probe,
        backoff_handle.get_result_async(),
        timeout=11.0,
    ).result
    assert backoff_result.outcome.code == MotionOutcome.SUCCEEDED, (
        backoff_result.outcome.detail
    )

    assert probe.pose is not None
    restore = Rotate.Goal()
    restore.angle = _normalize_angle(
        configured_start['theta'] - probe.pose[2]
    )
    restore_handle = wait_goal(probe, probe.rotate.send_goal_async(restore))
    assert restore_handle.accepted
    restore_result = wait_goal(
        probe,
        restore_handle.get_result_async(),
        timeout=6.0,
    ).result
    assert restore_result.outcome.code == MotionOutcome.SUCCEEDED, (
        restore_result.outcome.detail
    )

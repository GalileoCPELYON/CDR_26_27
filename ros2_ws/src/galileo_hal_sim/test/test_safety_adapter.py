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

"""Exercise race ordering, source freshness and the independent command gate."""

import math
import threading
import time
from types import SimpleNamespace
from typing import Any, cast

from galileo_config.geometry import Pose
from galileo_hal_sim.authority import MotionAuthority
from galileo_hal_sim.hal_sim_node import HalSim
from galileo_hal_sim.motion_state import MotionState
from galileo_hal_sim.odometry import DriftingOdometry, OdometryErrorModel
from galileo_hal_sim.uncertainty import ErrorBounds
from galileo_hal_sim.watchdog_node import CommandWatchdog
from galileo_interfaces.msg import DriveCommand
from galileo_interfaces.srv import EmergencyStop, SetMotionPermit
from nav_msgs.msg import Odometry


def test_no_command_can_overtake_an_acknowledged_estop() -> None:
    entered, release, acknowledged = threading.Event(), threading.Event(), threading.Event()
    output = []

    def publish(message: DriveCommand) -> None:
        if message.linear:
            entered.set()
            assert release.wait(1.0)
        output.append(message.linear)

    logger = SimpleNamespace(info=lambda _: None, warning=lambda _: None)
    node: Any = SimpleNamespace(
        _state_lock=threading.Lock(), _authority=MotionAuthority([], 1.0),
        _motion=MotionState(reserved=True), _source_reset=False,
        _command_sequence=0, _command_timeout=0.15,
        _cmd_pub=SimpleNamespace(publish=publish), get_logger=lambda: logger,
        _publish_estop_state=lambda: None, _publish_health=lambda: None,
    )
    node._stop = lambda: HalSim._publish_command(node)
    moving = threading.Thread(target=lambda: HalSim._publish_command(node, 0.4))
    moving.start()
    assert entered.wait(1.0)

    def stop() -> None:
        request = EmergencyStop.Request()
        request.engage = True
        HalSim._on_emergency_stop(node, request, EmergencyStop.Response())
        acknowledged.set()

    stopping = threading.Thread(target=stop)
    stopping.start()
    assert not acknowledged.wait(0.03)
    release.set()
    moving.join(1.0)
    stopping.join(1.0)
    assert acknowledged.is_set()
    HalSim._publish_command(node, 0.4)
    assert output == [0.4, 0.0, 0.0]


def test_acknowledging_a_fault_cannot_resume_the_reserved_motion() -> None:
    output: list[float] = []
    logger = SimpleNamespace(info=lambda _: None, warning=lambda _: None)
    node: Any = SimpleNamespace(
        _state_lock=threading.Lock(), _authority=MotionAuthority([], 1.0),
        _motion=MotionState(reserved=True), _source_reset=False,
        _command_sequence=0, _command_timeout=0.15,
        _cmd_pub=SimpleNamespace(publish=lambda message: output.append(message.linear)),
        get_logger=lambda: logger, _publish_estop_state=lambda: None,
        _publish_health=lambda: None,
    )
    node._stop = lambda: HalSim._publish_command(node)

    HalSim._record_fault(node, 'transient hardware fault')
    request = EmergencyStop.Request()
    request.engage = False
    HalSim._on_emergency_stop(node, request, EmergencyStop.Response())
    HalSim._publish_command(node, 0.4)

    assert node._motion.fault == ''
    assert node._motion.fault_generation == 1
    assert output == [0.0, 0.0]


def test_pose_freshness_includes_the_measurement_source_timestamp() -> None:
    now = time.monotonic()
    ros_now = 20.0
    clock = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=int(ros_now * 1e9)),
    )
    stamp = SimpleNamespace(sec=19, nanosec=0)
    node: Any = SimpleNamespace(
        _pose_lock=threading.Lock(), _pose=Pose(1.0, 1.0, 0.0),
        _pose_monotonic=now, _latest_stamp=stamp, get_clock=lambda: clock,
    )

    _, age = HalSim._pose_snapshot(node)
    assert age == 1.0
    node._latest_stamp = SimpleNamespace(sec=21, nanosec=0)
    _, age = HalSim._pose_snapshot(node)
    assert math.isinf(age)


def test_meaningful_rotation_requires_the_full_turning_envelope() -> None:
    node: Any = SimpleNamespace(
        _field_length=3.0, _field_width=2.0, _footprint_radius=0.2,
        _controller_config=SimpleNamespace(angle_tolerance=0.02),
    )

    assert not HalSim._rotation_has_clearance(node, Pose(0.1, 1.0, 0.0), 0.5)
    assert HalSim._rotation_has_clearance(node, Pose(0.1, 1.0, 0.0), 0.01)
    assert HalSim._rotation_has_clearance(node, Pose(1.0, 1.0, 0.0), 0.5)


def test_duplicate_and_reordered_measurements_never_refresh_odometry() -> None:
    faults: list[str] = []
    node: Any = SimpleNamespace(
        _source_reset=False, _pose_lock=threading.Lock(), _truth_seconds=None,
        _map_from_odom=Pose(0., 0., 0.), _odometry=DriftingOdometry(OdometryErrorModel(1., 0.)),
        _local_bounds=ErrorBounds(), _map_bounds=ErrorBounds(),
        _record_fault=faults.append, _ensure_action_servers=lambda: None,
    )
    message = Odometry()
    message.header.stamp.sec = 1
    message.pose.pose.orientation.w = 1.0
    HalSim._on_raw_odom(node, message)
    node._pose_monotonic = time.monotonic() - 10.0
    old = node._pose_monotonic
    HalSim._on_raw_odom(node, message)
    message.header.stamp.sec = 0
    message.header.stamp.nanosec = 990000000
    HalSim._on_raw_odom(node, message)
    assert node._pose_monotonic == old
    assert node._truth_seconds == 1.0
    message.header.stamp.nanosec = 0
    HalSim._on_raw_odom(node, message)
    assert node._source_reset
    assert faults and 'clock reset' in faults[-1]


def test_zero_quaternion_does_not_become_a_valid_yaw() -> None:
    faults: list[str] = []
    node = cast(HalSim, SimpleNamespace(
        _source_reset=False, _pose_lock=threading.Lock(), _truth_seconds=None,
        _record_fault=faults.append,
    ))
    message = Odometry()
    message.pose.pose.orientation.w = 0.0
    HalSim._on_raw_odom(node, message)
    assert faults and 'quaternion' in faults[-1]


def test_delayed_or_old_session_commands_cannot_restart_the_drive() -> None:
    outputs = []
    node: Any = SimpleNamespace(
        _timeout=0.15, _session='', _sequence=-1, _retired_sessions=set(),
        _publisher=SimpleNamespace(publish=lambda m: outputs.append(m.linear.x)),
        _publish_stop=lambda: outputs.append(0.0),
    )
    message = DriveCommand()
    message.session_id = 'first'
    message.sequence = 1
    message.valid_until = time.monotonic() + 0.1
    message.linear = 0.4
    CommandWatchdog._on_command(node, message)
    assert outputs[-1] == 0.4
    message.sequence = 2
    message.valid_until = time.monotonic() - 1.0
    CommandWatchdog._on_command(node, message)
    assert outputs[-1] == 0.0
    assert node._deadline < time.monotonic()
    message.session_id = 'second'
    message.sequence = 1
    message.linear = 0.0
    message.valid_until = time.monotonic() + 0.1
    CommandWatchdog._on_command(node, message)
    message.session_id = 'first'
    message.sequence = 3
    message.linear = 0.4
    CommandWatchdog._on_command(node, message)
    assert outputs[-1] == 0.0
    assert node._session == 'second'


def test_delayed_permission_cannot_rearm_a_required_guard() -> None:
    authority = MotionAuthority(['match'], 1.0)
    node: Any = SimpleNamespace(_state_lock=threading.Lock(), _authority=authority)
    request = SetMotionPermit.Request()
    request.session_id, request.source = authority.session, 'match'
    request.sequence, request.allowed, request.duration = 1, True, 0.5
    request.issued_at.sec = int(time.time()) - 2
    response = HalSim._on_permit(node, request, SetMotionPermit.Response())
    assert not response.accepted
    assert authority.causes(time.monotonic()) == ('match',)


def test_sensorless_recentering_preserves_previous_error_envelope() -> None:
    before, after = Pose(0.25, 1.0, 3.0), Pose(0.125, 1.0, math.pi)
    bounds = ErrorBounds(x=0.05, y=0.07, theta=0.02)
    bounds.recenter(before, after)
    assert after.x - bounds.x <= before.x - 0.05
    assert after.x + bounds.x >= before.x + 0.05
    assert bounds.y == 0.07
    assert bounds.theta >= abs(after.theta - before.theta) + 0.02
    bounds.advance(-1.0, 0.0, 2.0)
    covariance = bounds.covariance()
    assert covariance[0] > 0.0 and covariance[35] > 0.0
    assert covariance[14] == 1e6


def test_estop_rearm_cannot_acknowledge_a_source_clock_reset() -> None:
    warnings: list[str] = []
    node: Any = SimpleNamespace(
        _state_lock=threading.Lock(),
        _motion=MotionState(estopped=True, fault='source clock reset'),
        _source_reset=True,
        get_logger=lambda: SimpleNamespace(warning=warnings.append, info=lambda _: None),
        _publish_estop_state=lambda: None, _publish_health=lambda: None,
    )
    request = EmergencyStop.Request()
    request.engage = False
    response = HalSim._on_emergency_stop(node, request, EmergencyStop.Response())
    assert not response.active
    assert node._motion.fault == 'source clock reset'
    assert not any('Cleared latched fault' in message for message in warnings)

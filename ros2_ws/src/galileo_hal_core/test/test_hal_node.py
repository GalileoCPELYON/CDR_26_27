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

"""Race ordering, source freshness and latches of the contract, method by method."""

import asyncio
import math
import threading
import time
from types import SimpleNamespace
from typing import Any, Callable, List

from builtin_interfaces.msg import Time
from galileo_config.geometry import Pose
from galileo_hal_core.authority import MotionAuthority
from galileo_hal_core.backend import Estimate
from galileo_hal_core.hal_node import HalNode
from galileo_hal_core.motion_state import MotionState
from galileo_interfaces.srv import EmergencyStop, SetMotionPermit


def _logger(warnings: List[str]) -> Any:
    return SimpleNamespace(info=lambda _: None, warning=warnings.append)


def _node(grant: Callable[[str, float, bool], None], **state: Any) -> Any:
    """Stand in for a HalNode, with only what the methods under test touch."""
    node: Any = SimpleNamespace(
        _state_lock=threading.Lock(), _authority=MotionAuthority([], 1.0),
        _motion=MotionState(reserved=True), _source_reset=False,
        _config=SimpleNamespace(command_timeout=0.15),
        _backend=SimpleNamespace(grant=grant),
        get_logger=lambda: _logger([]),
        _publish_estop_state=lambda: None, _publish_health=lambda: None,
    )
    for name, value in state.items():
        setattr(node, name, value)
    node._stop = lambda: HalNode._grant(node, moving=False)
    node._record_fault = lambda detail, restart=False: HalNode._record_fault(
        node, detail, restart,
    )
    return node


def _estop(node: Any, engage: bool) -> EmergencyStop.Response:
    request = EmergencyStop.Request()
    request.engage = engage
    return HalNode._on_emergency_stop(node, request, EmergencyStop.Response())


def test_no_grant_can_overtake_an_acknowledged_estop() -> None:
    entered, release, acknowledged = threading.Event(), threading.Event(), threading.Event()
    granted: List[bool] = []

    def grant(_session: str, _valid_until: float, allowed: bool) -> None:
        if allowed:
            entered.set()
            assert release.wait(1.0)
        granted.append(allowed)

    node = _node(grant)
    moving = threading.Thread(target=lambda: HalNode._grant(node, moving=True))
    moving.start()
    assert entered.wait(1.0)

    def stop() -> None:
        _estop(node, True)
        acknowledged.set()

    stopping = threading.Thread(target=stop)
    stopping.start()
    assert not acknowledged.wait(0.03)
    release.set()
    moving.join(1.0)
    stopping.join(1.0)
    assert acknowledged.is_set()
    HalNode._grant(node, moving=True)
    assert granted == [True, False, False]


def test_a_grant_expires_with_the_first_authority_to_lapse() -> None:
    deadlines: List[float] = []
    node = _node(lambda _s, valid_until, _a: deadlines.append(valid_until))
    node._motion.deadline = time.monotonic() + 0.05
    HalNode._grant(node, moving=True)
    assert deadlines[-1] == node._motion.deadline
    node._motion.deadline = math.inf
    started = time.monotonic()
    HalNode._grant(node, moving=True)
    assert started < deadlines[-1] <= time.monotonic() + 0.15


def test_acknowledging_a_fault_cannot_resume_the_reserved_motion() -> None:
    granted: List[bool] = []
    node = _node(lambda _s, _v, allowed: granted.append(allowed))

    HalNode._record_fault(node, 'transient hardware fault')
    _estop(node, False)
    HalNode._grant(node, moving=True)

    assert node._motion.fault == ''
    assert node._motion.fault_generation == 1
    assert granted == [False, False]


def test_estop_rearm_cannot_acknowledge_a_backend_fault_that_requires_a_restart() -> None:
    warnings: List[str] = []
    node = _node(lambda _s, _v, _a: None, get_logger=lambda: _logger(warnings))
    HalNode.backend_fault(node, 'odometry clock reset', restart_required=True)
    _estop(node, True)
    response = _estop(node, False)
    assert not response.active
    assert node._source_reset
    assert node._motion.fault == 'odometry clock reset'
    assert not any('Cleared latched fault' in message for message in warnings)


def _estimate(seconds: int) -> Estimate:
    return Estimate(
        stamp=Time(sec=seconds), received=time.monotonic(),
        odom_pose=Pose(0.0, 0.0, 0.0), linear=0.0, angular=0.0,
        map_from_odom=Pose(1.0, 1.0, 0.0), revision=0,
        bounds=(0.01, 0.01, 0.01), covariance=(0.0,) * 36,
    )


def test_pose_freshness_includes_the_measurement_source_timestamp() -> None:
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(20.0 * 1e9)))
    backend = SimpleNamespace(estimate=lambda: _estimate(19))
    node: Any = SimpleNamespace(_backend=backend, get_clock=lambda: clock)

    estimate, age = HalNode._estimate_snapshot(node)
    assert estimate is not None and age == 1.0
    backend.estimate = lambda: _estimate(21)
    _, age = HalNode._estimate_snapshot(node)
    assert math.isinf(age)
    backend.estimate = lambda: None
    assert HalNode._estimate_snapshot(node) == (None, math.inf)


def test_delayed_permission_cannot_rearm_a_required_guard() -> None:
    authority = MotionAuthority(['match'], 1.0)
    node: Any = SimpleNamespace(_state_lock=threading.Lock(), _authority=authority)
    request = SetMotionPermit.Request()
    request.session_id, request.source = authority.session, 'match'
    request.sequence, request.allowed, request.duration = 1, True, 0.5
    request.issued_at.sec = int(time.time()) - 2
    response = HalNode._on_permit(node, request, SetMotionPermit.Response())
    assert not response.accepted
    assert authority.causes(time.monotonic()) == ('match',)


def test_a_correction_waits_for_its_exact_published_revision() -> None:
    """An older pose publication cannot acknowledge a newer correction."""
    def node(published: int) -> Any:
        async def sleep(duration: float) -> None:
            await asyncio.sleep(duration)

        return SimpleNamespace(
            _publication_lock=threading.Lock(), _published_revision=published,
            _config=SimpleNamespace(odom_stale_timeout=0.001, control_period=0.0001),
            _sleep=sleep, get_logger=lambda: _logger([]),
        )

    assert not asyncio.run(HalNode._await_published_correction(node(4), 5))
    assert asyncio.run(HalNode._await_published_correction(node(5), 5))

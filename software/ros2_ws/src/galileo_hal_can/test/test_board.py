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

"""The motor board seen from the Pi, against a fake board that speaks the catalogue."""

import math
import time
from typing import Callable, Iterator, List, Union

from fake_board import FakeMotorBoard, LoopbackBus
from galileo_can_catalog import Catalog, load_catalog
from galileo_config.body import MotionLimits
from galileo_config.geometry import Pose
from galileo_hal_can.backend import CanRun
from galileo_hal_can.board import Fault, LinkError, MotorBoard
from galileo_hal_can.configuration import CanSettings
from galileo_hal_can.transport import Frame
from galileo_hal_core.backend import Outcome, Progress, TranslateMotion
from galileo_interfaces.msg import MotionOutcome
import pytest


SETTINGS = CanSettings(
    channel='loopback', link_timeout=1.0, reply_timeout=0.05, attempts=3,
    heartbeat_timeout=0.35, grant_margin=0.005,
)
CAPS = MotionLimits(0.3, 1.5, 0.8, 4.0)


class Link:
    """A Pi-side board and a fake motor board joined by the loopback bus."""

    def __init__(self, catalog: Catalog, fake: bool = True, fingerprint: int = 0) -> None:
        self.catalog = catalog
        self.bus = LoopbackBus()
        self.fake = FakeMotorBoard(
            catalog, self.bus.board, fingerprint=fingerprint or None) if fake else None
        self.board = MotorBoard(catalog, self.bus.pi, time.time)
        self.bus.pi.start(self.board.on_frame)

    def board_fake(self) -> FakeMotorBoard:
        assert self.fake is not None
        return self.fake

    def drop(self, name: str) -> None:
        identifier = self.catalog.message(name).identifier
        self.bus.drop = lambda side, frame: frame.identifier == identifier

    def close(self) -> None:
        if self.fake is not None:
            self.fake.close()
        self.bus.pi.close()


def wait_for(predicate: Callable[[], bool], label: str, timeout: float = 2.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError(f'timed out waiting for {label}')


def revision(link: Link) -> int:
    estimate = link.board.estimate()
    return -1 if estimate is None else estimate.revision


def state(link: Link, txn: int) -> str:
    status = link.board.status(txn)
    return '' if status is None else status.state


def drive(link: Link, run: CanRun, timeout: float = 3.0) -> Outcome:
    """Step and grant the way the HAL does, every 20 ms, until the run ends."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        step: Union[Progress, Outcome] = run.step()
        if isinstance(step, Outcome):
            return step
        link.board.grant(True, 0.15)
        time.sleep(0.02)
    raise AssertionError('the motion never ended')


@pytest.fixture(scope='module')
def catalog() -> Catalog:
    return load_catalog()


@pytest.fixture
def link(catalog: Catalog) -> Iterator[Link]:
    subject = Link(catalog)
    subject.board.open_link(SETTINGS.link_timeout, SETTINGS.reply_timeout)
    declared, reason = subject.board.declare(Pose(1.0, 1.0, 0.0), (0.01, 0.01, 0.02), 0.05, 3)
    assert declared == 1, reason
    try:
        yield subject
    finally:
        subject.close()


def test_the_link_brings_the_boards_identity_and_profile(catalog: Catalog) -> None:
    """The profile and tolerances come from the board, never from a copy on the Pi."""
    link = Link(catalog)
    try:
        identity = link.board.open_link(1.0, 0.05)
        assert identity.boot_id == link.board_fake().boot_id
        assert identity.fingerprint == catalog.fingerprint
        assert identity.firmware_build == 0x1234
        profile = link.board.profile
        assert profile.limits.values == pytest.approx((0.4, 2.0, 0.8, 4.0))
        assert (profile.distance_tolerance, profile.angle_tolerance) == pytest.approx((0.01, 0.02))
    finally:
        link.close()


def test_a_board_on_another_catalogue_refuses_the_link(catalog: Catalog) -> None:
    """Two builds of different catalogues never drive together."""
    link = Link(catalog, fingerprint=0xDEADBEEF)
    try:
        with pytest.raises(LinkError, match='catalog_mismatch'):
            link.board.open_link(1.0, 0.05)
    finally:
        link.close()


def test_a_silent_bus_fails_the_link(catalog: Catalog) -> None:
    """Nobody answers: the HAL must not start."""
    link = Link(catalog, fake=False)
    try:
        with pytest.raises(LinkError, match='did not answer'):
            link.board.open_link(0.2, 0.05)
    finally:
        link.close()


def test_the_estimate_carries_the_declared_correction(link: Link) -> None:
    """Pose, correction, revision and envelope of one instant, from five frames."""
    wait_for(lambda: revision(link) == 1, 'revision 1')
    estimate = link.board.estimate()
    assert estimate is not None
    assert (estimate.pose.x, estimate.pose.y, estimate.pose.theta) == pytest.approx(
        (1.0, 1.0, 0.0), abs=1e-3)
    assert estimate.bounds == pytest.approx((0.01, 0.01, 0.02))
    assert estimate.covariance[0] == pytest.approx(0.002 ** 2)
    assert estimate.covariance[14] == 1e6
    assert abs(time.time() - (estimate.stamp.sec + estimate.stamp.nanosec * 1e-9)) < 0.1


def test_a_new_revision_waits_for_its_correction(link: Link) -> None:
    """An estimate is never paired with the correction of another revision."""
    wait_for(lambda: revision(link) == 1, 'revision 1')
    link.drop('correction')
    declared, _ = link.board.declare(Pose(2.0, 1.0, 0.0), (0.01, 0.01, 0.02), 0.05, 3)
    assert declared == 2
    time.sleep(0.3)
    estimate = link.board.estimate()
    assert estimate is not None and estimate.revision == 1
    link.bus.drop = lambda side, frame: False
    wait_for(lambda: revision(link) == 2, 'revision 2', 1.0)
    estimate = link.board.estimate()
    assert estimate is not None and estimate.pose.x == pytest.approx(2.0, abs=1e-3)


def test_a_missing_frame_holds_the_estimate(link: Link) -> None:
    """Three frames of four are not an estimate: freshness stops, nothing is invented."""
    wait_for(lambda: link.board.estimate() is not None, 'an estimate')
    link.drop('estimate_sigma')
    time.sleep(0.05)
    held = link.board.estimate()
    time.sleep(0.2)
    assert link.board.estimate() is held


def test_duplicates_and_reordered_frames_never_refresh(catalog: Catalog) -> None:
    """Only a newer complete sample replaces the estimate."""
    board = MotorBoard(catalog, LoopbackBus().pi, time.time)

    def feed(name: str, **values: object) -> None:
        message = catalog.message(name)
        board.on_frame(Frame(message.identifier, message.encode(values)))

    def sample(stamp: int) -> None:
        feed('estimate_pose', stamp_ms=stamp, x=0.1, y=0.2, theta=0.3)
        feed('estimate_twist', stamp_ms=stamp, linear=0.0, angular=0.0, revision=0)
        feed('estimate_bounds', stamp_ms=stamp, x=0.01, y=0.01, theta=0.01)
        feed('estimate_sigma', stamp_ms=stamp, x=0.001, y=0.001, theta=0.001)

    feed('motors_heartbeat', boot_id=7, uptime_ms=1_000, status=set())
    sample(1_000)
    assert board.estimate() is None  # no correction yet
    feed('correction', revision=0, x=0.0, y=0.0, theta=0.0)
    first = board.estimate()
    assert first is not None and first.odom_pose.x == pytest.approx(0.1)
    sample(1_000)
    sample(980)
    assert board.estimate() is first
    sample(1_020)
    assert board.estimate() is not first
    board.on_frame(Frame(catalog.message('estimate_pose').identifier, bytes(3)))
    assert board.measurement_rejected


def test_a_motion_resent_runs_once(link: Link) -> None:
    """The board answers a repeated transaction; it never drives it twice."""
    txn = link.board.begin(TranslateMotion(0.1), CAPS)
    link.board.resend(txn)
    link.board.resend(txn)
    run = CanRun(link.board, txn, SETTINGS, Progress(distance_remaining=0.1), False)
    assert drive(link, run).code == MotionOutcome.SUCCEEDED
    fake = link.board_fake()
    assert fake.executed[txn] == 1
    assert fake.applied[txn] == pytest.approx((0.3, 1.5))
    assert fake.table_pose.x == pytest.approx(1.1, abs=2e-3)


def test_a_lost_command_is_sent_again(link: Link) -> None:
    """No answer within reply_timeout: the same transaction goes out again."""
    lost: List[Frame] = []
    identifier = link.catalog.message('motion_translate').identifier

    def lose_first(side: str, frame: Frame) -> bool:
        if frame.identifier == identifier and not lost:
            lost.append(frame)
            return True
        return False

    link.bus.drop = lose_first
    txn = link.board.begin(TranslateMotion(-0.05), CAPS)
    run = CanRun(link.board, txn, SETTINGS, Progress(distance_remaining=-0.05), False)
    assert drive(link, run).code == MotionOutcome.SUCCEEDED
    assert len(link.bus.sent(link.catalog, 'pi', 'motion_translate')) == 2
    assert link.board_fake().executed[txn] == 1


def test_a_board_that_never_answers_loses_the_motion(link: Link) -> None:
    """After every attempt, the motion ends TRANSPORT_LOST instead of hanging."""
    link.drop('motion_translate')
    txn = link.board.begin(TranslateMotion(0.1), CAPS)
    run = CanRun(link.board, txn, SETTINGS, Progress(distance_remaining=0.1), False)
    assert drive(link, run).code == MotionOutcome.TRANSPORT_LOST
    assert len(link.bus.sent(link.catalog, 'pi', 'motion_translate')) == SETTINGS.attempts


def test_the_right_to_drive_expires_on_the_board(link: Link) -> None:
    """Without renewal the board stops on its own, and says so."""
    txn = link.board.begin(TranslateMotion(0.5), CAPS)
    link.board.grant(True, 0.06)
    wait_for(lambda: state(link, txn) == 'stopped', 'a stop')
    status = link.board.status(txn)
    assert status is not None and status.cause == 'expired'
    run = CanRun(link.board, txn, SETTINGS, Progress(), False)
    assert run.step() == Outcome(
        MotionOutcome.TRANSPORT_LOST, 'the right to drive expired on the motor board')


def test_a_withdrawn_grant_stops_and_forgets_the_motion(link: Link) -> None:
    """allowed=false stops whatever runs."""
    txn = link.board.begin(TranslateMotion(0.5), CAPS)
    link.board.grant(True, 0.15)
    time.sleep(0.05)
    link.board.grant(False, 0.0)
    wait_for(lambda: state(link, txn) == 'stopped', 'a stop')
    status = link.board.status(txn)
    assert status is not None and status.cause == 'revoked'


def test_a_declaration_is_refused_while_moving(link: Link) -> None:
    """The board keeps its own guard, whatever the HAL checked first."""
    link.board.begin(TranslateMotion(0.5), CAPS)
    link.board.grant(True, 0.15)
    time.sleep(0.05)
    declared, reason = link.board.declare(Pose(1.0, 1.0, 0.0), (0.01, 0.01, 0.02), 0.05, 3)
    assert declared is None and 'moving' in reason


def test_a_restarted_board_is_a_fault_that_needs_a_restart(link: Link) -> None:
    """A new boot_id: motions, declaration and correction are gone on the board."""
    link.board_fake().reboot()
    faults: List[Fault] = []

    def restarted() -> bool:
        faults.extend(link.board.check(time.monotonic(), 0.35))
        return bool(faults)

    wait_for(restarted, 'the restart fault')
    assert faults[0].restart_required and 'restarted' in faults[0].detail


def test_a_silent_board_is_a_fault(link: Link) -> None:
    """No heartbeat for heartbeat_timeout: the HAL latches a fault, once."""
    link.board_fake().silent = True
    time.sleep(0.45)
    faults = link.board.check(time.monotonic(), 0.35)
    assert [fault.restart_required for fault in faults] == [False]
    assert 'silent' in faults[0].detail
    assert link.board.check(time.monotonic(), 0.35) == []


def test_motor_status_comes_from_the_heartbeat(link: Link) -> None:
    """The HAL refuses a motion while the board reports a motor offline."""
    wait_for(lambda: link.board.motors_online, 'motors online')
    health = link.board.health
    assert health['warnings'] == frozenset({'left_encoder'})
    battery = health['battery']
    assert isinstance(battery, float) and math.isclose(battery, 24.2)

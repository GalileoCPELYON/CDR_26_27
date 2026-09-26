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

"""Exercise the real C++ client against a deliberately slow ROS action server."""

from pathlib import Path
import subprocess
import time
from typing import Any, Callable, Iterator
import uuid

from ament_index_python.packages import get_package_prefix
from galileo_interfaces.action import NavigateTo, RunSequence
from galileo_interfaces.msg import MatchState, MotionOutcome
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
import yaml


class Harness:
    """Hold each child result until the test explicitly confirms its stop."""

    def __init__(self, folder: Path) -> None:
        namespace = '/transport_' + uuid.uuid4().hex
        self.node = Node('probe', namespace=namespace)
        self.children: list[tuple[Any, Future]] = []
        self.server = ActionServer(
            self.node, NavigateTo, 'navigation/navigate_to', self.execute,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.match = self.node.create_publisher(
            MatchState, 'match/state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.client = ActionClient(self.node, RunSequence, 'strategy/run_sequence')
        tree = folder / 'tree.xml'
        tree.write_text('<root BTCPP_format="4"><BehaviorTree ID="Main">'
                        '<AlwaysSuccess/></BehaviorTree></root>')
        sequence = folder / 'sequence.xml'
        sequence.write_text('<root BTCPP_format="4"><BehaviorTree ID="Drive">'
                            '<NavigateTo target="start"/></BehaviorTree></root>')
        values: dict[str, Any] = {
            'themes.names': ['test'], 'theme': 'test',
            'themes.test.tree_file': str(tree),
            'themes.test.sequence_files': [str(sequence)],
            'themes.test.points.names': ['start'],
            'tick_period': 0.02,
            'action.acceptance_timeout': 1.0,
            'action.result_timeout': 2.0,
            'action.cancel_timeout': 0.5,
        }
        for side in ('yellow', 'blue'):
            for key, value in (('x', 1.0), ('y', 1.0), ('theta', 0.0)):
                values[f'themes.test.points.{side}.{key}'] = [value]
        parameters = folder / 'parameters.yaml'
        parameters.write_text(yaml.safe_dump({'/**': {'ros__parameters': values}}))
        binary = Path(get_package_prefix('galileo_strategy')) / 'lib/galileo_strategy/strategy'
        self.log = (folder / 'strategy.log').open('w+')
        self.process = subprocess.Popen(
            [str(binary), '--ros-args', '--params-file', str(parameters),
             '-r', '__ns:=' + namespace], stdout=self.log, stderr=subprocess.STDOUT,
        )

    async def execute(self, goal: Any) -> NavigateTo.Result:
        """Wait even after accepting cancellation, as a slow remote server would."""
        finish: Future = Future()
        self.children.append((goal, finish))
        await finish
        result = NavigateTo.Result()
        if goal.is_cancel_requested:
            goal.canceled()
            result.outcome.code = MotionOutcome.CANCELED
        else:
            goal.succeed()
            result.outcome.code = MotionOutcome.SUCCEEDED
        return result

    def wait(self, condition: Callable[[], bool], timeout: float = 5.0) -> None:
        """Spin the probe until the assertion becomes true within its budget."""
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            assert self.process.poll() is None, 'strategy process exited'
        assert condition(), 'condition did not complete within its budget'

    def ready(self) -> None:
        """Discover both peers before issuing commands."""
        self.wait(self.client.server_is_ready)
        self.wait(lambda: self.match.get_subscription_count() > 0)
        message = MatchState()
        message.state = MatchState.PREPARING
        message.duration = 100.0
        self.match.publish(message)
        # Wait for the C++ subscription to consume its first latched state.
        until = time.monotonic() + 0.1
        self.wait(lambda: time.monotonic() >= until)

    def play(self) -> Any:
        """Return the accepted outer goal; semantic refusals carry a result."""
        goal = RunSequence.Goal()
        goal.sequence = 'Drive'
        future = self.client.send_goal_async(goal)
        self.wait(future.done)
        assert future.result().accepted
        return future.result()

    def close(self) -> None:
        """Stop the subprocess and release any pending fake executions."""
        for _, future in self.children:
            if not future.done():
                future.set_result(None)
        self.process.terminate()
        try:
            self.process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=3.0)
        self.client.destroy()
        self.server.destroy()
        self.node.destroy_node()
        self.log.close()


@pytest.fixture
def harness(tmp_path: Path) -> Iterator[Harness]:
    """Run a fresh namespace and strategy process for each failure scenario."""
    rclpy.init()
    probe = Harness(tmp_path)
    try:
        probe.ready()
        yield probe
    finally:
        probe.close()
        rclpy.shutdown()


def test_sequence_cancel_waits_for_the_child_terminal_result(harness: Harness) -> None:
    goal = harness.play()
    harness.wait(lambda: len(harness.children) == 1)
    result = goal.get_result_async()
    cancel = goal.cancel_goal_async()
    harness.wait(cancel.done)
    child, finish = harness.children[0]
    harness.wait(lambda: child.is_cancel_requested)
    assert not result.done(), 'accepting a cancel is not confirmation of a stop'
    finish.set_result(None)
    harness.wait(result.done)
    assert result.result().result.code == RunSequence.Result.CANCELED


def test_unconfirmed_stop_refuses_new_sequences_until_late_reconciliation(
    harness: Harness,
) -> None:
    goal = harness.play()
    harness.wait(lambda: len(harness.children) == 1)
    result = goal.get_result_async()
    goal.cancel_goal_async()
    harness.wait(result.done)
    assert result.result().result.code == RunSequence.Result.FAILED
    assert 'unconfirmed' in result.result().result.detail
    refused = harness.play().get_result_async()
    harness.wait(refused.done)
    assert refused.result().result.code == RunSequence.Result.REFUSED
    assert len(harness.children) == 1
    harness.children[0][1].set_result(None)
    # The late result must release only the original command's channel.
    until = time.monotonic() + 0.1
    harness.wait(lambda: time.monotonic() >= until)
    retry = harness.play().get_result_async()
    harness.wait(lambda: len(harness.children) == 2)
    harness.children[1][1].set_result(None)
    harness.wait(retry.done)
    assert retry.result().result.code == RunSequence.Result.SUCCEEDED
    assert result.result().result.code == RunSequence.Result.FAILED


def test_missing_result_is_bounded_without_an_operator_cancel(harness: Harness) -> None:
    goal = harness.play()
    harness.wait(lambda: len(harness.children) == 1)
    result = goal.get_result_async()
    child, finish = harness.children[0]
    harness.wait(lambda: child.is_cancel_requested)
    finish.set_result(None)
    harness.wait(result.done)
    assert result.result().result.code == RunSequence.Result.FAILED

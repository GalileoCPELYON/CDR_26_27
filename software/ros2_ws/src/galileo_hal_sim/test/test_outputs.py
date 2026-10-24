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

"""The board's outputs to Gazebo: sent on change, and again to a new subscriber."""

from galileo_hal_sim.actuators_node import Outputs


def test_an_unchanged_output_is_sent_once() -> None:
    outputs = Outputs()
    assert outputs.due('lift', 0.0, 1)
    assert not outputs.due('lift', 0.0, 1)


def test_a_moving_output_is_sent_at_every_step() -> None:
    outputs = Outputs()
    assert all(outputs.due('lift', step * 0.001, 1) for step in range(5))


def test_a_subscriber_that_matched_since_hears_the_held_value() -> None:
    """A volatile bridge started late would otherwise never get the command."""
    outputs = Outputs()
    assert outputs.due('vacuum_low_left', 1.0, 0)
    assert outputs.due('vacuum_low_left', 1.0, 1)
    assert not outputs.due('vacuum_low_left', 1.0, 1)


def test_each_output_is_judged_on_its_own() -> None:
    outputs = Outputs()
    assert outputs.due('lift', 0.0, 1)
    assert outputs.due('vacuum_low_left', 0.0, 1)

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

"""Page order of the operator screen, without Qt."""

from galileo_hmi.pages import Navigator, next_step, Page, PURPOSE, section, STEPS, TOOLS


def test_the_preparation_is_ordered_and_ends_with_the_match() -> None:
    assert STEPS == (Page.COLOUR, Page.STRATEGY, Page.CALIBRATION, Page.MATCH)
    assert next_step(Page.COLOUR) is Page.STRATEGY
    assert next_step(Page.CALIBRATION) is Page.MATCH
    assert next_step(Page.MATCH) is None
    assert next_step(Page.MAP) is None, 'a tool is not a step'


def test_every_page_says_what_it_is_for() -> None:
    assert set(PURPOSE) == set(Page)


def test_the_screen_opens_on_the_first_step_and_any_page_is_one_touch_away() -> None:
    pages = Navigator()
    assert pages.current is Page.COLOUR
    pages.go_to(Page.MAP)
    assert pages.current is Page.MAP
    pages.go_to(Page.MATCH)
    assert pages.current is Page.MATCH


def test_armed_the_screen_stays_on_the_match_page() -> None:
    pages = Navigator()
    pages.go_to(Page.STRATEGY)
    pages.set_locked(True)
    assert pages.current is Page.MATCH
    pages.go_to(Page.CALIBRATION)
    assert pages.current is Page.MATCH


def test_a_new_match_starts_again_from_the_first_step() -> None:
    pages = Navigator()
    pages.go_to(Page.MAP)
    pages.set_locked(True)
    pages.set_locked(False)
    assert pages.current is Page.COLOUR


def test_tools_sit_under_the_tools_entry_of_the_rail() -> None:
    assert TOOLS == (Page.MAP, Page.SEQUENCES, Page.ACTUATORS)
    for tool in TOOLS:
        assert section(tool) is Page.TOOLS
        assert next_step(tool) is None
    assert section(Page.TOOLS) is Page.TOOLS
    assert section(Page.CALIBRATION) is Page.CALIBRATION

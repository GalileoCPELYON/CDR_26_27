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

"""Page history of the operator screen, without Qt."""

from galileo_hmi.pages import Navigator, Page


def test_pages_open_on_top_of_each_other_and_back_retraces_them() -> None:
    pages = Navigator()
    assert pages.current is Page.HOME
    assert not pages.can_go_back and not pages.can_go_home
    pages.go_to(Page.STRATEGY)
    pages.go_to(Page.MAP)
    assert pages.current is Page.MAP and pages.can_go_back
    pages.back()
    assert pages.current is Page.STRATEGY
    pages.back()
    pages.back()
    assert pages.current is Page.HOME


def test_home_forgets_the_way_back() -> None:
    pages = Navigator()
    pages.go_to(Page.PREPARATION)
    pages.go_to(Page.MAP)
    pages.home()
    assert pages.current is Page.HOME and not pages.can_go_back


def test_reopening_the_current_page_adds_no_step_back() -> None:
    pages = Navigator()
    pages.go_to(Page.MAP)
    pages.go_to(Page.MAP)
    pages.back()
    assert pages.current is Page.HOME


def test_armed_the_screen_stays_on_the_match_page() -> None:
    pages = Navigator()
    pages.go_to(Page.STRATEGY)
    pages.set_locked(True)
    assert pages.current is Page.MATCH
    pages.go_to(Page.PREPARATION)
    pages.back()
    pages.home()
    assert pages.current is Page.MATCH
    assert not pages.can_go_back and not pages.can_go_home


def test_the_match_page_is_never_opened_by_hand() -> None:
    pages = Navigator()
    pages.go_to(Page.MATCH)
    assert pages.current is Page.HOME


def test_a_new_match_starts_again_from_home() -> None:
    pages = Navigator()
    pages.go_to(Page.STRATEGY)
    pages.set_locked(True)
    pages.set_locked(False)
    assert pages.current is Page.HOME and not pages.can_go_back

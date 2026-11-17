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

"""Failure-oriented tests for motion ownership and independent inhibits."""

from galileo_hal_core.authority import MotionAuthority


def test_expired_or_released_ownership_cannot_be_revived() -> None:
    authority = MotionAuthority([], 1.0)
    assert authority.lease_request(0, authority.session, '', 0.8, False, 0.0)[0]
    token = authority.lease
    generation = authority.generation
    assert authority.permits_goal(token, 0.1)
    assert not authority.permits_goal('', 0.1)
    assert not authority.lease_request(1, authority.session, token, 0.8, True, 0.81)[0]
    assert authority.generation > generation
    assert not authority.permits_goal(token, 0.82)
    assert authority.lease_request(0, authority.session, '', 0.8, False, 1.0)[0]
    assert authority.lease != token
    assert not authority.lease_request(2, authority.session, token, 0.0, False, 1.1)[0]


def test_release_inhibits_an_active_motion_without_allowing_token_reuse() -> None:
    authority = MotionAuthority([], 1.0)
    authority.lease_request(0, authority.session, '', 1.0, False, 0.0)
    token, generation = authority.lease, authority.generation
    assert authority.lease_request(2, authority.session, token, 0.0, True, 0.1)[0]
    assert authority.generation != generation
    assert not authority.lease_request(1, authority.session, token, 1.0, True, 0.2)[0]
    assert not authority.lease_request(0, authority.session, '', 1.0, True, 0.2)[0]


def test_every_required_permit_must_be_fresh_and_independently_cleared() -> None:
    authority = MotionAuthority(['match', 'perception'], 1.0)
    assert authority.causes(0.0) == ('match', 'perception')
    assert authority.set_permit(authority.session, 'match', 1, True, 1.0, 0.0)[0]
    assert authority.causes(0.1) == ('perception',)
    assert not authority.permits_goal('', 0.1)
    assert authority.set_permit(authority.session, 'perception', 1, True, 0.2, 0.0)[0]
    assert authority.permits_goal('', 0.1)
    generation = authority.generation
    assert authority.causes(0.21) == ('perception',)
    assert authority.generation > generation
    assert not authority.set_permit(authority.session, 'perception', 1, True, 1.0, 0.3)[0]
    assert not authority.set_permit('old session', 'perception', 2, True, 1.0, 0.3)[0]
    assert authority.set_permit(authority.session, 'perception', 2, True, 1.0, 0.3)[0]
    assert authority.causes(1.01) == ('match',)


def test_tokens_are_session_bound_and_duration_is_bounded() -> None:
    authority = MotionAuthority([], 1.0)
    assert not authority.lease_request(0, 'old', '', 0.5, False, 0.0)[0]
    for duration in (-1.0, 0.0, 1.01, float('nan'), float('inf')):
        assert not authority.lease_request(0, authority.session, '', duration, False, 0.0)[0]


def test_ownership_for_a_pose_declaration_ignores_missing_safety_permits() -> None:
    """Declaring a pose moves nothing, so a withheld permit must not block it."""
    authority = MotionAuthority(['match'], 1.0)
    assert authority.owns('', 0.0)
    assert not authority.permits_goal('', 0.0)
    authority.set_permit(authority.session, 'match', 1, True, 1.0, 0.0)
    authority.lease_request(0, authority.session, '', 1.0, False, 0.0)
    token = authority.lease
    assert authority.owns(token, 0.5)
    assert not authority.owns('', 0.5)
    assert not authority.owns(token, 1.5)


def test_only_a_perception_interruption_is_a_preemption() -> None:
    authority = MotionAuthority(['match', 'perception'], 1.0)
    authority.set_permit(authority.session, 'match', 1, True, 1.0, 0.0)
    authority.set_permit(authority.session, 'perception', 1, True, 1.0, 0.0)
    authority.lease_request(0, authority.session, '', 1.0, False, 0.0)
    assert not authority.preempted
    generation = authority.generation
    authority.set_permit(authority.session, 'perception', 2, False, 1.0, 0.1)
    assert authority.generation > generation and authority.preempted
    # Granted again at once: the interruption, and its cause, remain.
    authority.set_permit(authority.session, 'perception', 3, True, 1.0, 0.12)
    assert authority.causes(0.12) == () and authority.preempted
    authority.set_permit(authority.session, 'match', 2, False, 1.0, 0.2)
    assert not authority.preempted
    authority.lease_request(2, authority.session, authority.lease, 0.0, True, 0.3)
    assert authority.interrupted_by == ()

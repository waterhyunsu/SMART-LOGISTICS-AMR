"""Contradictory D results and missing A observations must hold the MOCK slot."""
from contextlib import closing
from dataclasses import replace
import sqlite3
from types import SimpleNamespace

import pytest

from mission_manager.navigation_commands import Conditions, NavigationCommands, NavigationError


READY = Conditions(stamp=10, pose=(0, 0, 0), hardware=True, navigation=True,
                   approved=True, stopped=True)
STOPPED = dict(stopped=True, no_active_goal=True, no_pending_dispatch=True)


@pytest.fixture
def rig(tmp_path):
    r = SimpleNamespace(sample=READY, sent=[], canceled=[], now=10)
    with closing(NavigationCommands(
            tmp_path / 'ledger', sample=lambda: r.sample, clock=lambda: r.now,
            dispatch=r.sent.append, request_cancel=r.canceled.append)) as r.commands:
        yield r


def start(r):
    r.commands.submit('A', 'S1', READY.map_revision)
    ticket, = r.sent
    assert r.commands.report(ticket, 1, 'ACCEPTED')
    return ticket


@pytest.mark.parametrize('cancel_denied', [False, True])
def test_canceled_without_recorded_intent_needs_review(rig, cancel_denied):
    a = rig.commands
    ticket = start(rig)
    if cancel_denied:
        rig.sample = replace(READY, cancel_available=False)
        with pytest.raises(NavigationError, match='cancel_unavailable'):
            a.cancel('A')
    assert a.report(ticket, 2, 'CANCELED', **STOPPED)
    assert a.get('A')['state'] == 'REVIEW'
    assert a.context()['blocked_reason'] == 'review'
    assert not a.report(ticket, 3, 'SUCCEEDED', nav2_error_code=0)
    assert not rig.canceled


@pytest.mark.parametrize('waypoints', ['S1', ('S', 'S'), ('S', ''), ('S', None)])
def test_malformed_waypoints_cannot_authorize_dispatch(rig, waypoints):
    rig.sample = replace(READY, waypoints=waypoints)
    with pytest.raises(NavigationError, match='result_unknown') as error:
        rig.commands.submit('A', 'S', READY.map_revision)
    assert error.value.status == 503
    assert not rig.sent
    with pytest.raises(NavigationError, match='unknown_command'):
        rig.commands.get('A')


@pytest.mark.parametrize(('sample', 'now'), [
    (None, 10), (READY, None), (READY, True), (READY, float('nan')),
    (replace(READY, map_revision=' '), 10),
])
def test_unreadable_observation_latches_review_before_late_success(rig, sample, now):
    ticket = start(rig)
    rig.sample, rig.now = sample, now
    with pytest.raises(NavigationError, match='result_unknown') as error:
        rig.commands.context()
    assert error.value.status == 503
    rig.sample, rig.now = READY, 10
    assert not rig.commands.report(ticket, 2, 'SUCCEEDED', nav2_error_code=0)
    assert rig.commands.get('A')['state'] == 'REVIEW'


@pytest.mark.parametrize('sample', [replace(READY, pose=(10**400, 0, 0)),
                                    replace(READY, stamp=10**400)])
def test_unrepresentable_pose_or_stamp_never_proves_readiness(rig, sample):
    rig.sample, rig.now = sample, 10.0
    context = rig.commands.context()
    assert context['current_pose'] is None
    assert context['blocked_reason'] == 'not_ready'


@pytest.mark.parametrize('in_flight', [False, True])
def test_failed_review_write_cannot_revive_queued_or_moving_goal(rig, in_flight):
    a = rig.commands
    if in_flight:
        ticket = start(rig)
    else:
        a.submit('A', 'S1', READY.map_revision)
        ticket, = rig.sent

    a._db.execute("""CREATE TRIGGER deny_review BEFORE UPDATE ON navigation_commands
                     WHEN NEW.state='REVIEW'
                     BEGIN SELECT RAISE(ABORT, 'review unavailable'); END""")
    rig.sample = replace(READY, map_revision='other-map')
    with pytest.raises(sqlite3.Error, match='review unavailable'):
        a.context()
    rig.sample = READY
    with pytest.raises(sqlite3.Error, match='review unavailable'):
        a.get('A')
    a._db.execute('DROP TRIGGER deny_review')

    if in_flight:
        assert not a.report(ticket, 2, 'SUCCEEDED', nav2_error_code=0)
    else:
        sent = []
        a.dispatch_queued(ticket, lambda: sent.append(ticket))
        assert not sent
    assert a.get('A')['state'] == 'REVIEW'
    assert a.context()['blocked_reason'] == 'review'
    assert a.claim_logistics('mission', 'token') == 'owner_busy'
    assert a.confirm_idle('A', approved=True, no_active_goal=True, no_pending_dispatch=True)
    assert a.submit('B', 'HOME', READY.map_revision)['state'] == 'ACCEPTED'


@pytest.mark.parametrize('event', ['CANCELED', 'ABORTED', 'REJECTED'])
@pytest.mark.parametrize('stopped', [False, None])
def test_stop_report_conflicting_with_observation_needs_review(rig, event, stopped):
    a = rig.commands
    if event == 'REJECTED':
        a.submit('A', 'S1', READY.map_revision)
        ticket, = rig.sent
    else:
        ticket = start(rig)
        if event == 'CANCELED':
            a.cancel('A')
    rig.sample = replace(READY, stopped=stopped)
    assert a.report(ticket, 2, event, **STOPPED)
    rig.sample = READY
    assert a.get('A')['state'] == 'REVIEW'
    assert not a.report(ticket, 3, 'SUCCEEDED', nav2_error_code=0)
    assert not a.context()['can_cancel']

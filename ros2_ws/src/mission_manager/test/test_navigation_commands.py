"""#49: A owns the receipt and D events. Tests never start ROS."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import replace
import sqlite3
from types import SimpleNamespace
from uuid import UUID

import pytest


MAP = 'classroom-example-01'


@contextmanager
def rejected(status, reason):
    from mission_manager.navigation_commands import NavigationError
    with pytest.raises(NavigationError, match=f'^{reason}$') as error:
        yield
    assert error.value.status == status


@pytest.mark.parametrize('bad', ['', '가', 'a.b', 'a\n', 'x' * 65, True, None])
def test_invalid_ids(bad):
    from mission_manager.navigation_commands import validate_command_id
    with rejected(422, 'invalid_id'):
        validate_command_id(bad)


@pytest.mark.parametrize('bad', ['', ' \n', None, 3, False, '\ud800'])
def test_invalid_fields(bad):
    from mission_manager.navigation_commands import validate_command
    with rejected(422, 'invalid_request'):
        validate_command('a', 'S1', bad)
    with rejected(422, 'invalid_request'):
        validate_command('a', bad, MAP)


@pytest.fixture
def rig(tmp_path):
    from mission_manager.navigation_commands import Conditions, NavigationCommands
    r = SimpleNamespace(now=20.0, sent=[], canceled=[], path=tmp_path / 'ledger.sqlite')
    r.inputs = Conditions(pose=(2.2, 2.35, 0.), stamp=r.now, hardware=True, navigation=True,
                          stopped=True, approved=True)
    r.sample = lambda: r.inputs
    r.dispatch = r.sent.append
    r.request_cancel = r.canceled.append

    def start():
        return NavigationCommands(r.path, sample=lambda: r.sample(), clock=lambda: r.now,
                                  dispatch=lambda t: r.dispatch(t),
                                  request_cancel=lambda t: r.request_cancel(t))
    r.start = start
    r.a = start()
    yield r
    r.a.close()


def submit(r, key='A', destination='S1', revision=MAP):
    return r.a.submit(key, destination, revision)


def test_reservation_and_cancel_are_durable_before_callbacks(rig):
    r = rig

    def read_committed():
        with sqlite3.connect(r.path) as db:
            return db.execute('SELECT state,goal_uuid FROM navigation_commands').fetchone()

    seen = []
    r.dispatch = r.request_cancel = lambda ticket: seen.append((ticket, read_committed()))
    receipt = submit(r)
    ticket, committed = seen[0]
    assert ticket.step_id and ticket.attempt_id and ticket.mission_id and ticket.plan_version == 1
    assert committed == ('ACCEPTED', receipt['goal_uuid'])
    assert UUID(ticket.goal_uuid).hex == receipt['goal_uuid']
    assert r.a.cancel('A')['revision'] == 2
    assert seen == [(ticket, committed), (ticket, ('CANCELING', ticket.goal_uuid))]
    assert r.a.cancel('A') == submit(r) == r.a.get('A')
    assert len(seen) == 2
    assert not r.a.context()['can_cancel']


@pytest.mark.parametrize(('change', 'reason'), [
    ({'pose': None}, 'not_ready'), ({'pose': (0, float('inf'), 1)}, 'not_ready'),
    ({'stamp': 19.}, 'not_ready'), ({'stamp': 21.}, 'not_ready'),
    ({'hardware': False}, 'not_ready'), ({'navigation': False}, 'not_ready'),
    ({'approved': False}, 'not_ready'), ({'stopped': False}, 'not_ready'),
    ({'logistics_busy': True}, 'owner_busy'), ({'logistics_busy': None}, 'not_ready'),
])
def test_refused_id_cannot_be_delayed_into_a_trip(rig, change, reason):
    r = rig
    good = r.inputs
    r.inputs = replace(good, **change)
    assert r.a.context()['blocked_reason'] == reason
    if 'pose' in change or 'stamp' in change:
        assert r.a.context()['current_pose'] is None
    with rejected(409, reason):
        submit(r)
    r.a.close()
    r.inputs = good
    r.a = r.start()
    for op in (lambda: submit(r), lambda: r.a.get('A'), lambda: r.a.cancel('A')):
        with rejected(409, reason):
            op()
    with rejected(409, 'command_id_conflict'):
        submit(r, destination='HOME')
    assert r.sent == []


def test_simultaneous_writers_get_only_one_goal_and_no_queue(rig):
    r = rig

    def race(key):
        from mission_manager.navigation_commands import NavigationError
        try:
            return submit(r, key)['goal_uuid']
        except NavigationError as exc:
            return exc.reason

    with ThreadPoolExecutor(8) as pool:
        ids = list(pool.map(race, ['A', 'B'] * 12))
    assert ids.count('owner_busy') == 12 and ids.count(r.sent[0].goal_uuid) == 12
    assert len(r.sent) == 1
    with pytest.raises(BlockingIOError):
        r.start()


def test_dispatch_precheck_and_live_readiness_loss(rig):
    r = rig
    samples = iter([r.inputs, replace(r.inputs, approved=False)])
    r.sample = lambda: next(samples, r.inputs)
    assert submit(r)['state'] == 'REVIEW'
    assert not r.sent
    assert r.a.context()['blocked_reason'] == 'review'
    with rejected(409, 'not_ready'):
        submit(r, 'B')


@pytest.mark.parametrize('loss', [{'navigation': False}, {'logistics_busy': True},
                                  {'map_revision': 'changed'}, {'stamp': 0}])
def test_loss_latches_review_and_blocks_late_results(rig, loss):
    r = rig
    submit(r)
    t = r.sent[0]
    assert r.a.report(t, 2, 'ACCEPTED')
    original = r.inputs
    r.inputs = replace(original, **loss)
    assert r.a.get('A')['state'] == 'REVIEW'
    r.inputs = original
    assert not r.a.report(t, 3, 'SUCCEEDED', nav2_error_code=0)
    assert r.a.context()['blocked_reason'] == 'review'


def test_restart_review_needs_explicit_matching_closure(rig):
    r = rig
    submit(r)
    r.a.close()
    r.a = r.start()
    assert submit(r)['state'] == 'REVIEW'
    r.a.close()
    r.a = r.start()
    assert r.a.get('A')['revision'] == 2
    assert not r.a.report(r.sent[0], 1, 'ACCEPTED')
    assert len(r.sent) == 1
    with rejected(409, 'cancel_unavailable'):
        r.a.cancel('A')
    assert not r.a.confirm_idle('A', approved=True, no_active_goal=True)
    assert not r.a.confirm_idle('wrong', **PROOF)
    assert r.a.confirm_idle('A', **PROOF)
    assert r.a.get('A')['state'] == 'CLOSED_UNCONFIRMED'
    assert submit(r, 'B')['state'] == 'ACCEPTED'


PROOF = dict(approved=True, no_active_goal=True, no_pending_dispatch=True)


def test_never_seen_command_can_be_retired_only_with_proof(rig):
    r = rig
    with rejected(404, 'unknown_command'):
        r.a.get('lost')
    assert not r.a.retire('lost', **PROOF)
    assert r.a.retire('lost', reconciled=True, **PROOF)
    r.a.close()
    r.a = r.start()
    for op in (lambda: submit(r, 'lost'), lambda: r.a.get('lost'), lambda: r.a.cancel('lost')):
        with rejected(409, 'retired_command'):
            op()
    assert not r.sent
    receipt = submit(r)
    assert not r.a.retire('A', reconciled=True, **PROOF)
    assert r.a.get('A') == receipt


def test_correlated_wait_resume_and_separate_home(rig):
    r = rig
    first = submit(r)
    t = r.sent[0]
    for key in ('goal_uuid', 'command_id', 'map_revision', 'mission_id', 'waypoint_id',
                'attempt_id', 'step_id', 'plan_version'):
        assert not r.a.report(replace(t, **{key: True if key == 'plan_version' else 'old'}),
                              8, 'ACCEPTED')
    assert r.a.get('A') == first
    assert not r.a.report(t, True, 'ACCEPTED')
    assert r.a.report(t, 10, 'ACCEPTED')
    assert not r.a.report(t, 10, 'SUCCEEDED', nav2_error_code=0)
    assert r.a.report(t, 13, 'WAITING_OBSTACLE')
    assert r.a.get('A')['state'] == 'WAITING_OBSTACLE'
    assert r.a.report(t, 15, 'NAVIGATING')
    assert r.a.get('A')['revision'] == 4
    assert r.a.report(t, 19, 'SUCCEEDED', nav2_error_code=0)
    assert r.a.get('A')['state'] == 'ARRIVED'
    assert len(r.sent) == 1
    home = submit(r, 'B', 'HOME')
    assert r.sent[1].step_id == '' and home['goal_uuid'] != first['goal_uuid']
    assert not r.a.report(t, 20, 'CANCELED')
    assert r.a.cancel('A')['state'] == 'ARRIVED'
    assert not r.canceled and r.a.get('B') == home


@pytest.mark.parametrize(('accepted', 'code'), [(False, 0), (True, 1), (True, False), (True, None)])
def test_bad_success_is_never_arrival(rig, accepted, code):
    r = rig
    submit(r)
    if accepted:
        r.a.report(r.sent[0], 1, 'ACCEPTED')
    r.a.report(r.sent[0], 2, 'SUCCEEDED', nav2_error_code=code)
    assert r.a.get('A')['state'] == 'REVIEW'


def test_unavailable_cancel_and_final_success_race(rig):
    r = rig
    r.inputs = replace(r.inputs, cancel_available=False)
    first = submit(r)
    with rejected(409, 'cancel_unavailable'):
        r.a.cancel('A')
    assert r.a.get('A') == first
    r.inputs = replace(r.inputs, cancel_available=True)
    assert r.a.context()['can_cancel']
    assert r.a.cancel('A')['state'] == 'CANCELING'
    assert r.a.report(r.sent[0], 1, 'ACCEPTED')
    assert r.a.get('A')['state'] == 'CANCELING'
    assert r.a.report(r.sent[0], 2, 'SUCCEEDED', nav2_error_code=0)
    assert r.a.cancel('A')['state'] == 'ARRIVED'
    assert len(r.canceled) == 1


@pytest.mark.parametrize(('event', 'result'), [('CANCELED', 'CANCELED'), ('ABORTED', 'FAILED')])
@pytest.mark.parametrize('missing', ['stopped', 'no_pending_dispatch', 'no_active_goal', None])
def test_final_failure_needs_stop_and_renewed_approval(rig, event, result, missing):
    r = rig
    submit(r)
    t = r.sent[0]
    r.a.report(t, 1, 'ACCEPTED')
    if event == 'CANCELED':
        r.a.cancel('A')
    proof = dict(stopped=True, no_active_goal=True, no_pending_dispatch=True)
    if missing:
        proof[missing] = False
    r.a.report(t, 4, event, **proof)
    assert r.a.get('A')['state'] == ('REVIEW' if missing else result)
    assert not r.a.context()['ready']
    r.a.close()
    r.a = r.start()
    assert not r.a.context()['ready']
    assert r.a.confirm_idle('A', **PROOF)
    assert r.a.context()['ready']


@pytest.mark.parametrize('action', ['dispatch', 'request_cancel'])
def test_uncertain_transmission_not_resent(rig, action):
    r = rig
    def lost(ticket):
        raise TimeoutError
    setattr(r, action, lost)
    with rejected(503, 'result_unknown'):
        submit(r)
        if action == 'request_cancel':
            r.a.cancel('A')
    assert submit(r)['state'] == 'REVIEW'
    assert r.a.get('A')['state'] == 'REVIEW'


def test_context_pose_and_readiness_share_one_timestamp(rig):
    r = rig
    ticks = iter((20.999, 21.0, 21.0))
    r.a._clock = lambda: next(ticks, 21.0)
    first = r.a.context()
    assert first['ready'] and first['current_pose'] is not None
    assert not r.a.context()['ready']


def test_accepted_cancel_remains_idempotent_after_restart(rig):
    r = rig
    submit(r)
    assert r.a.cancel('A')['state'] == 'CANCELING'
    r.a.close()
    r.a = r.start()
    assert r.a.cancel('A') == r.a.get('A')
    assert r.a.get('A')['state'] == 'REVIEW' and len(r.canceled) == 1


def test_uint64_events_and_replayed_lower_sequence(rig):
    r = rig
    submit(r)
    t = r.sent[0]
    assert not r.a.report(t, 2**64, 'ACCEPTED')
    assert r.a.report(t, 2**63 + 1, 'ACCEPTED')
    assert not r.a.report(t, 2**63, 'SUCCEEDED', nav2_error_code=0)
    assert r.a.report(t, 2**64 - 1, 'SUCCEEDED', nav2_error_code=0)
    assert r.a.get('A')['state'] == 'ARRIVED'


def test_transient_sample_error_does_not_persist_as_bad_map(rig):
    r = rig
    def broken():
        raise TimeoutError
    r.sample = broken
    with rejected(503, 'result_unknown'):
        submit(r)
    assert not r.sent
    r.sample = lambda: r.inputs
    with rejected(404, 'unknown_command'):
        r.a.get('A')


def test_storage_error_never_dispatches(rig):
    r = rig
    with sqlite3.connect(r.path) as db:
        db.execute("""CREATE TRIGGER deny BEFORE INSERT ON navigation_commands
                      BEGIN SELECT RAISE(ABORT, 'write failure'); END""")
    with pytest.raises(sqlite3.Error):
        submit(r)
    assert not r.sent
    with rejected(404, 'unknown_command'):
        r.a.get('A')


def test_refuse_non_navigation_database_without_writing(rig, tmp_path):
    db_path = tmp_path / 'unrelated.sqlite'
    with sqlite3.connect(db_path) as db:
        db.execute('CREATE TABLE jobs (id INTEGER PRIMARY KEY)')
    before = db_path.read_bytes()
    rig.path = db_path
    with pytest.raises(ValueError, match='MOCK'):
        rig.start()
    assert db_path.read_bytes() == before

"""Local two-port control rehearsal. Optionally inject #61's real navigation module."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import asdict, replace
import os
import sqlite3
import threading

import httpx
import pytest

from .navigation import FieldNavigation, NavigationError
from .server import FieldSession, serve
from .test_destinations import EXTRA, packet
from .test_navigation import FIVE, FakeDriver, Transport, Trial, initial_observation
from .web_control import FieldConsole


ROOT = '/api/field'


def e_adapter():
    if os.environ.get('MOVEIT_TEST_E_NAVIGATION') == '1':
        from app import navigation
        return navigation


@contextmanager
def panel(owner, database, *, revision='v', mode=None):
    with serve(FieldSession(), navigation=owner) as session:
        with FieldConsole(*session, mode=mode or owner.mode, revision=revision,
                          database=database, e_navigation=e_adapter()) as console:
            with console.serve() as (port, key):
                assert session[1] != key
                with httpx.Client(base_url=f'http://127.0.0.1:{port}', trust_env=False,
                                  headers={'Authorization': 'Bearer ' + key}) as client:
                    yield console, client


@pytest.fixture
def trip(tmp_path):
    t = Trial(tmp_path/'a.db', FIVE)
    yield t
    t.app.close()


def prepare(client, stop='S1', revision='v'):
    return client.post(ROOT + '/prepare', json=dict(waypoint_id=stop, map_revision=revision))


def action(client, p, name='submit', **kwargs):
    return client.post(f'{ROOT}/{p.command_id}/{name}', **kwargs)


def finish(t, proposal):
    cid, waypoint = proposal.command_id, proposal.waypoint_id
    t.tick()
    t.nav.state = 'active'
    t.tick(stopped=False, no_active_goal=False)
    assert t.app.get(cid)['state'] == 'NAVIGATING'
    t.nav.state = 'succeeded'
    t.tick()
    t.data = replace(t.data, pose=t.points[waypoint])
    t.quiet()
    t.tick()
    assert t.app.get(cid)['state'] == 'ARRIVED'


@pytest.mark.parametrize('change', [
    {'recovery_reason': 'unexpected'},
    {'recovery_reason': 'restart', 'ready': True},
    {'recovery_reason': 'result_timeout', 'blocked_reason': 'not_ready'},
    {'extra': 'unexpected'},
])
def test_invalid_recovery_context_never_prepares_a_goal(tmp_path, trip, monkeypatch, change):
    context = trip.app.context
    monkeypatch.setattr(trip.app, 'context', lambda: dict(context(), **change))
    with panel(trip.app, tmp_path/'web.db') as (fc, client):
        assert prepare(client).status_code == 503
        assert fc.pending() is None and not trip.nav.sent


def test_two_ports_two_independent_legs(tmp_path, trip):
    journal = tmp_path/'web.db'
    with panel(trip.app, journal) as (fc, client):
        state = client.get(ROOT).json()
        assert state['context']['waypoints'] == ['S1', 'S2', 'G1', 'G2']
        assert not state['context']['ready'] and 'current_pose' not in state['context']
        assert prepare(client, 'HOME').status_code == 409
        assert prepare(client, revision='old').status_code == 409
        req = prepare(client).json()
        outbound = fc.pending()
        assert req == asdict(outbound) == prepare(client).json()
        assert prepare(client, 'S2').status_code == 409
        assert action(client, outbound).status_code == 409
        assert not trip.nav.sent
        fc.grant(outbound, trip.app.grant)
        assert client.get(ROOT).json()['granted']
        with ThreadPoolExecutor(max_workers=2) as pool:
            replies = list(pool.map(lambda _: action(client, outbound).json(), range(2)))
        assert replies[0] == replies[1] and replies[0]['state'] == 'ACCEPTED'
        assert fc.pending() is None
        assert prepare(client).status_code == 409
        finish(trip, outbound)
        assert client.get(ROOT).json()['receipt']['state'] == 'ARRIVED'
        assert client.get(ROOT).json()['context']['waypoints'] == ['HOME']
        back = prepare(client, 'HOME').json()
        assert back['command_id'] != outbound.command_id
        assert action(client, outbound, 'cancel').status_code == 409
        assert len(trip.nav.sent) == 1
        home = fc.pending()
        receipt = fc.grant_and_submit(home, trip.app.grant).result(timeout=4)
        assert receipt['state'] == 'ACCEPTED'
        assert receipt['goal_uuid'] != replies[0]['goal_uuid']
        finish(trip, home)
        assert not client.get(ROOT).json()['context']['waypoints']
        assert trip.nav.sent == [FIVE['S1'], FIVE['HOME']]
    if e_adapter():
        with sqlite3.connect(journal) as db:
            assert db.execute('SELECT waypoint_id, attempts, state FROM nav_commands ORDER BY rowid'
                              ).fetchall() == [('S1', 1, 'ARRIVED'), ('HOME', 1, 'ARRIVED')]


def test_http_input_cannot_grant(tmp_path, trip):
    with panel(trip.app, tmp_path/'web.db') as (fc, client):
        page = client.get('/')
        assert page.status_code == 200 and 'MOVEIT' in page.text
        assert client.headers['Authorization'].split()[1] not in page.text
        assert client.get(ROOT).headers['cache-control'] == 'no-store'
        for headers, code in [({'authorization': 'Bearer wrong'}, 401),
                              ({'origin': 'http://untrusted.invalid'}, 403),
                              ({'host': 'untrusted.invalid'}, 403)]:
            assert client.get(ROOT, headers=headers).status_code == code
        assert client.get(ROOT + '?secret=x').status_code == 403
        assert client.get('/api/nav/config').status_code == 404
        assert client.get('/api/nav/map').status_code == 404
        for body in ('{"waypoint_id":"G2","map_revision":"v","approved":true}',
                     '{"waypoint_id":"G1","waypoint_id":"G2","map_revision":"v"}',
                     '{"command_id":"fake","waypoint_id":"G2","map_revision":"v"}',
                     'x'*1025):
            assert client.post(ROOT + '/prepare', content=body,
                               headers={'content-type': 'application/json'}).status_code == 422
        assert fc.pending() is None
        prepare(client, 'G2')
        req = fc.pending()
        assert action(client, req, 'grant').status_code == 404
        assert action(client, req, json={'approved': True}).status_code == 422
        assert action(client, req, 'discard').status_code == 200
        with pytest.raises(ValueError, match='stale'):
            fc.grant(req, trip.app.grant)
        assert action(client, req).status_code == 409
        assert not trip.nav.sent and not trip.app.context()['ready']


@pytest.mark.parametrize('operation', ['submit', 'cancel'])
def test_reply_loss_recovers_by_query_only(tmp_path, trip, monkeypatch, operation):
    journal = tmp_path/'web.db'
    called = []
    original = getattr(trip.app, operation)

    def lost(*args):
        original(*args)
        called.append(args)
        raise OSError('private error')

    monkeypatch.setattr(trip.app, operation, lost)
    with panel(trip.app, journal) as (fc, client):
        prepare(client)
        p = fc.pending()
        fc.grant(p, trip.app.grant)
        if operation == 'cancel':
            assert action(client, p).json()['state'] == 'ACCEPTED'
            trip.tick()
        response = action(client, p, operation)
        assert response.status_code == 503 and 'private' not in response.text
    with panel(trip.app, journal) as (fc, client):
        state = client.get(ROOT).json()
        assert state['proposal'] == asdict(p) and fc.pending() is None
        expected = 'ACCEPTED' if operation == 'submit' else 'CANCELING'
        assert state['receipt']['state'] == expected
        assert action(client, p, operation).json()['state'] == expected
        assert prepare(client, 'S2').status_code == 409
        assert len(called) == 1


def test_no_send_when_observation_expires_or_logistics_claims(tmp_path, trip):
    with panel(trip.app, tmp_path/'web.db') as (fc, client):
        trip.tick(logistics_idle=False)
        assert not client.get(ROOT).json()['context']['located']
        assert prepare(client).status_code == 409
        trip.tick()
        prepare(client)
        p = fc.pending()
        fc.grant(p, trip.app.grant)
        trip.now += .19
        assert action(client, p).status_code == 409
        assert client.get(ROOT).json()['phase'] == 'REJECTED'
        assert not trip.nav.sent


def test_web_proposal_and_local_logistics_exclude_each_other(tmp_path, trip):
    with panel(trip.app, tmp_path/'web.db') as (fc, client):
        prepare(client)
        p = fc.pending()
        # A draft alone must not seize ownership from the logistics service.
        token = trip.app.reserve_logistics('m1')
        status = client.get(ROOT)
        assert token not in status.text
        ctx = status.json()['context']
        assert ctx['blocked_reason'] == 'owner_busy' and not ctx['waypoints']
        with pytest.raises(NavigationError):
            fc.grant(p, trip.app.grant)
        assert action(client, p).status_code == 409
        assert not trip.app.finish_logistics('m1', token, reconciled=True)
        trip.tick()
        assert trip.app.finish_logistics('m1', token, reconciled=True)
        fc.grant(p, trip.app.grant)
        with pytest.raises(NavigationError, match='owner_busy'):
            trip.app.reserve_logistics('m2')
        assert action(client, p).json()['state'] == 'ACCEPTED'
        with pytest.raises(NavigationError, match='owner_busy'):
            trip.app.reserve_logistics('m2')


@pytest.mark.parametrize('request_kind', ['poll', 'submit', 'duplicate'])
def test_stalled_reply_cannot_delay_cancel_or_rollback_receipt(tmp_path, trip, monkeypatch,
                                                              request_kind):
    journal = tmp_path/'web.db'
    with panel(trip.app, journal) as (fc, client):
        prepare(client)
        p = fc.pending()
        fc.grant(p, trip.app.grant)
        if request_kind != 'submit':
            assert action(client, p).json()['state'] == 'ACCEPTED'
        started, release = threading.Event(), threading.Event()

        async def stall():
            if not started.is_set():
                started.set()
                assert await asyncio.to_thread(release.wait, 5)

        adapter = e_adapter()
        if adapter and request_kind == 'submit':
            # E reads the receipt inside nav_refresh before returning its POST.
            get = adapter.HttpNavigationClient.get

            async def delayed_get(self, cid):
                result = await get(self, cid)
                await stall()
                return result

            monkeypatch.setattr(adapter.HttpNavigationClient, 'get', delayed_get)
        else:
            api = fc._api
            expected = 'commands' if request_kind == 'submit' else 'commands/' + p.command_id

            async def delayed(path, **kwargs):
                result = await api(path, **kwargs)
                if path == expected:
                    await stall()
                return result

            monkeypatch.setattr(fc, '_api', delayed)

        with ThreadPoolExecutor(max_workers=1) as pool:
            pending = (pool.submit(client.get, ROOT) if request_kind == 'poll'
                       else pool.submit(action, client, p))
            try:
                assert started.wait(3)
                trip.tick()
                assert action(client, p, 'cancel', timeout=2).json()['state'] == 'CANCELING'
                assert trip.driver.revoked == [trip.nav.goal_id]
            finally:
                release.set()
            # This stale ACCEPTED response was read before cancellation.
            assert pending.result().status_code == 503
        assert client.get(ROOT).json()['receipt']['state'] == 'CANCELING'
        assert len(trip.nav.sent) == 1
        if adapter:
            with sqlite3.connect(journal) as db:
                assert db.execute('SELECT attempts,state FROM nav_commands').fetchall() == [
                    (1, 'CANCELING')]


def test_approval_does_not_survive_console_restart(tmp_path, trip):
    db = tmp_path/'web.db'
    with panel(trip.app, db) as (fc, client):
        prepare(client)
        p = fc.pending()
        fc.grant(p, trip.app.grant)
    with panel(trip.app, db) as (fc, client):
        assert fc.pending() == p and not client.get(ROOT).json()['granted']
        assert action(client, p).status_code == 409
        assert action(client, p, 'discard').is_success
    with pytest.raises(ValueError, match='journal identity'):
        with panel(trip.app, db, revision='next'):
            pytest.fail('wrong revision accepted')


def test_local_refusal_does_not_issue_an_approval(tmp_path, trip):
    with panel(trip.app, tmp_path/'web.db') as (fc, client):
        prepare(client)
        p = fc.pending()

        def deny(command_id, destination, **options):
            assert (command_id, destination) == (p.command_id, p.waypoint_id)
            assert options == dict(plan_id='verified', path=((0., 0.), (.85, 0.)), plan_stamp=10.)
            raise RuntimeError('operator refused')

        with pytest.raises(RuntimeError, match='operator refused'):
            fc.grant_and_submit(p, deny, plan_id='verified', path=((0., 0.), (.85, 0.)), plan_stamp=10.)
        assert not client.get(ROOT).json()['granted']
        assert action(client, p).status_code == 409 and not trip.nav.sent


def test_unknown_after_send_never_issues_a_second_id(tmp_path, trip, monkeypatch):
    calls = []

    def no_confirmation(*args):
        calls.append(args)
        raise TimeoutError

    monkeypatch.setattr(trip.app, 'submit', no_confirmation)
    journal = tmp_path/'web.db'
    with panel(trip.app, journal) as (fc, client):
        prepare(client)
        p = fc.pending()
        fc.grant(p, trip.app.grant)
        assert action(client, p).status_code == 503
    with panel(trip.app, journal) as (fc, client):
        assert client.get(ROOT).status_code == 503
        assert action(client, p).status_code == 503
        assert prepare(client).status_code == 409
        assert len(calls) == 1 and not trip.nav.sent


def test_owner_restart_retains_review(tmp_path):
    db = tmp_path/'web.db'
    for first in (True, False):
        t = Trial(tmp_path/'owner.db', FIVE)
        try:
            with panel(t.app, db) as (fc, client):
                if first:
                    prepare(client)
                    p = fc.pending()
                    fc.grant_and_submit(p, t.app.grant).result(timeout=4)
                    t.tick()
                else:
                    state = client.get(ROOT).json()
                    assert state['receipt']['state'] == 'REVIEW'
                    assert state['context']['blocked_reason'] == 'review'
                    assert not state['context']['located'] and not t.nav.sent
                    assert prepare(client).status_code == 409
        finally:
            t.app.close()


def test_receipt_identity_conflict_stays_unknown(tmp_path, trip, monkeypatch):
    with panel(trip.app, tmp_path/'web.db') as (fc, client):
        prepare(client)
        p = fc.pending()
        accepted = fc.grant_and_submit(p, trip.app.grant).result(timeout=4)
        for change in ({'goal_uuid': 'a'*32}, {'command_id': 'other'}, {'state': 'ARRIVED'},
                       {'revision': 0}, {'map_revision': 'old'}):
            monkeypatch.setattr(trip.app, 'get', lambda cid: accepted | change)
            assert client.get(ROOT).status_code == 503
            assert action(client, p).status_code == 503
            assert prepare(client).status_code == 409


def test_reconciled_synthetic_real_never_uses_a_bench_session(tmp_path):
    files, revision = packet(tmp_path/'packet', extra=EXTRA)
    driver, nav = FakeDriver(), Transport()
    owner = FieldNavigation(tmp_path/'owner.db', revision, files, nav, driver, clock=lambda: 10.)
    try:
        owner.step(initial_observation(10., revision, FIVE['HOME']))
        with panel(owner, tmp_path/'other.db', revision=revision, mode='BENCH') as (fc, client):
            assert client.get(ROOT).status_code == 503
            assert prepare(client, 'S2', revision).status_code == 503
        with panel(owner, tmp_path/'web.db', revision=revision) as (fc, client):
            assert client.get(ROOT).json()['context']['mode'] == 'REAL'
            assert prepare(client, 'S2', revision).status_code == 200
            p = fc.pending()
            assert action(client, p).status_code == 409
            fc.grant(p, owner.grant)
            assert action(client, p).json()['state'] == 'ACCEPTED'
            assert action(client, p, 'cancel').json()['state'] == 'CANCELING'
            assert not nav.sent and not driver.goal
    finally:
        owner.close()


@pytest.mark.skipif(os.getenv('MOVEIT_TEST_FIELD_BROWSER') != '1', reason='opt-in local Chromium')
@pytest.mark.parametrize('width,height', [(780, 360), (1366, 768)])
def test_screen_reconnect_and_cancel(tmp_path, trip, width, height):
    from playwright.sync_api import expect, sync_playwright

    with panel(trip.app, tmp_path/'web.db') as (fc, client), sync_playwright() as pw:
        browser = pw.chromium.launch()
        page = browser.new_page(viewport={'width': width, 'height': height})
        requests = []
        page.on('request', lambda r: requests.append(r.url) if r.method == 'POST' else None)
        page.goto(str(client.base_url))

        def login():
            page.locator('#key').fill(client.headers['Authorization'].split()[1])
            page.locator('#connect').click()
            expect(page.locator('#mode')).to_contain_text('BENCH')

        login()
        expect(page.locator('#stops button')).to_have_count(4)
        page.screenshot(path=tmp_path/'stops.png')
        page.get_by_role('button', name='G2', exact=True).click()
        page.locator('#prepare').click()
        expect(page.locator('#state')).to_have_text('G2 · 현장 승인 대기')
        p = fc.pending()
        assert not trip.nav.sent
        assert page.evaluate('!localStorage.length && !sessionStorage.length')
        page.reload()
        expect(page.locator('#login')).to_be_visible()
        login()
        expect(page.locator('#cid')).to_have_text(p.command_id)
        assert page.evaluate('document.documentElement.scrollWidth') <= width
        assert page.evaluate('document.documentElement.scrollHeight') <= height
        claim = trip.app.reserve_logistics('loading')
        expect(page.locator('#state')).to_have_text('물류 작업 점유 중')
        expect(page.locator('#submit')).to_be_hidden()
        trip.tick()
        assert trip.app.finish_logistics('loading', claim, reconciled=True)
        fc.grant(p, trip.app.grant)
        page.locator('#submit').click()
        expect(page.locator('#state')).to_have_text('G2 · 접수 완료')
        trip.tick()
        trip.nav.state = 'active'
        trip.tick(stopped=False, no_active_goal=False)
        expect(page.locator('#state')).to_have_text('G2 · 이동 중')
        page.screenshot(path=tmp_path/'moving.png')
        page.context.set_offline(True)
        expect(page.locator('#state')).to_have_text('상태 미확인')
        expect(page.locator('#cancel')).to_be_disabled()
        page.context.set_offline(False)
        expect(page.locator('#state')).to_have_text('G2 · 이동 중')
        page.locator('#cancel').click()
        expect(page.locator('#state')).to_have_text('G2 · 취소 처리 중')
        assert trip.driver.revoked == [trip.nav.goal_id]
        assert len(trip.nav.sent) == 1
        assert [url.split('/')[-1] for url in requests] == ['prepare', 'submit', 'cancel']
        browser.close()


def test_repeated_poll_is_read_only_and_review_cannot_become_arrival(tmp_path, trip, monkeypatch):
    with panel(trip.app, tmp_path/'web.db') as (fc, client):
        prepare(client)
        p = fc.pending()
        fc.grant_and_submit(p, trip.app.grant).result(timeout=4)
        trip.app.halt()
        held = client.get(ROOT).json()['receipt']
        assert held['state'] == 'REVIEW'
        writes = fc._db.total_changes
        assert client.get(ROOT).json()['receipt'] == held
        assert fc._db.total_changes == writes
        # A late arrival, even with a higher revision, cannot clear REVIEW.
        newer = dict(held, revision=held['revision'] + 1)
        monkeypatch.setattr(trip.app, 'get', lambda cid: dict(newer, state='ARRIVED'))
        assert client.get(ROOT).status_code == 503
        assert fc._latest()[2] == held
        monkeypatch.setattr(trip.app, 'get', lambda cid: dict(newer, state='CLOSED_UNCONFIRMED'))
        assert client.get(ROOT).json()['receipt']['state'] == 'CLOSED_UNCONFIRMED'
        assert prepare(client, 'HOME').status_code == 409
        assert not trip.nav.sent


@pytest.mark.parametrize('cancel', [False, True])
def test_higher_revision_cannot_restart_canceled_or_arrived_goal(tmp_path, trip, monkeypatch, cancel):
    with panel(trip.app, tmp_path/'web.db') as (fc, client):
        prepare(client)
        p = fc.pending()
        fc.grant_and_submit(p, trip.app.grant).result(timeout=4)
        if cancel:
            trip.tick()
            trip.nav.state = 'active'
            trip.tick(stopped=False, no_active_goal=False)
            assert action(client, p, 'cancel').json()['state'] == 'CANCELING'
        else:
            finish(trip, p)
        previous = client.get(ROOT).json()['receipt']
        assert previous['state'] == ('CANCELING' if cancel else 'ARRIVED')
        newer = dict(previous, revision=previous['revision'] + 1)
        monkeypatch.setattr(trip.app, 'get', lambda cid: dict(newer, state='NAVIGATING'))
        assert client.get(ROOT).status_code == 503
        assert fc._latest()[2] == previous
        if cancel:
            # A goal may finish while cancellation is still pending.
            monkeypatch.setattr(trip.app, 'get', lambda cid: dict(newer, state='ARRIVED'))
            assert client.get(ROOT).json()['receipt']['state'] == 'ARRIVED'

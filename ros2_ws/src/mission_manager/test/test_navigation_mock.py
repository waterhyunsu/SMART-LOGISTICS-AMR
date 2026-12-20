"""Local-only operator walkthrough and lifecycle tests."""
import asyncio
import sqlite3

from aiohttp.test_utils import TestClient, TestServer
import pytest


BASE = '/v1/navigation'
COMMANDS = BASE + '/commands'


async def wait_for(client, key, expected):
    async with asyncio.timeout(3):
        while True:
            async with client.get(f'{COMMANDS}/{key}') as response:
                assert response.status == 200
                body = await response.json()
                if body['state'] == expected:
                    return body
            await asyncio.sleep(.01)


async def start(client, key, waypoint):
    async with client.get(BASE + '/context') as response:
        context = await response.json()
        assert context['mode'] == 'MOCK' and context['ready']
    async with client.post(COMMANDS, json=dict(command_id=key, waypoint_id=waypoint,
                                              map_revision=context['map_revision'])) as response:
        assert response.status == 200
        assert (await response.json())['state'] == 'ACCEPTED'
    return context['current_pose']


def test_go_and_return_are_separate(tmp_path):
    from mission_manager.navigation_mock import create_app

    async def run():
        app = create_app(tmp_path / 'demo.db', 'obstacle', interval=.08)
        async with TestClient(TestServer(app, host='127.0.0.1')) as client:
            before = await start(client, 'go', 'S1')
            waiting = await wait_for(client, 'go', 'WAITING_OBSTACLE')
            arrived = await wait_for(client, 'go', 'ARRIVED')
            assert arrived['revision'] == 5 and waiting['goal_uuid'] == arrived['goal_uuid']
            assert await start(client, 'return', 'HOME') != before
            await wait_for(client, 'return', 'ARRIVED')
            async with client.get(BASE + '/context') as response:
                assert (await response.json())['current_pose'] == before

    asyncio.run(run())


def test_cancel_requires_fresh_approval_and_manual_restart_uses_review(tmp_path):
    from mission_manager.navigation_mock import create_app, main
    db = tmp_path / 'demo.db'

    async def run():
        app = create_app(db, 'hold', interval=.02)
        async with TestClient(TestServer(app, host='127.0.0.1')) as client:
            await start(client, 'test', 'S1')
            await wait_for(client, 'test', 'NAVIGATING')
            async with client.post(COMMANDS + '/test/cancel') as response:
                assert (await response.json())['state'] == 'CANCELING'
            await wait_for(client, 'test', 'CANCELED')
            async with client.get(BASE + '/context') as response:
                assert not (await response.json())['ready']

    asyncio.run(run())
    main(['--database', str(db), '--confirm-idle', 'test'])

    async def stop_active():
        app = create_app(db, 'hold', interval=.02)
        async with TestClient(TestServer(app, host='127.0.0.1')) as client:
            await start(client, 'again', 'S1')
        app = create_app(db, 'arrive', interval=.01)
        async with TestClient(TestServer(app, host='127.0.0.1')) as client:
            await asyncio.sleep(.1)
            await wait_for(client, 'again', 'REVIEW')

    asyncio.run(stop_active())


def test_cli_binds_loopback_and_does_not_accept_real(tmp_path, monkeypatch):
    from mission_manager import navigation_mock
    args = ['--database', str(tmp_path / 'demo.db')]
    for option in (['--mode', 'REAL'], ['--host', '0.0.0.0']):
        with pytest.raises(SystemExit):
            navigation_mock.main(args + option)
    bound = []

    def capture(app, *, host, port):
        bound.append((host, port))
        asyncio.run(app.cleanup())

    monkeypatch.setattr(navigation_mock.web, 'run_app', capture)
    navigation_mock.main(args + ['--port', '18766'])
    assert bound == [('127.0.0.1', 18766)]


def test_shutdown_interrupts_arrival_before_aiohttp_drains_tasks(tmp_path):
    """run_app waits for request-created tasks between shutdown and cleanup."""
    from mission_manager.navigation_mock import create_app
    db = tmp_path / 'stop.db'

    async def run():
        app = create_app(db, 'arrive', interval=.06)
        async with TestClient(TestServer(app, host='127.0.0.1')) as client:
            await start(client, 'interrupted', 'S1')
            await app.shutdown()
            await asyncio.sleep(.2)
        app = create_app(db)
        async with TestClient(TestServer(app, host='127.0.0.1')) as client:
            async with client.get(COMMANDS + '/interrupted') as response:
                assert (await response.json())['state'] == 'REVIEW'

    asyncio.run(run())


@pytest.mark.parametrize('failed_state', ['NAVIGATING', 'ARRIVED', 'CANCELED'])
def test_background_write_failure_requires_review_and_clean_shutdown(tmp_path, failed_state):
    from mission_manager.navigation_mock import create_app

    async def run():
        db = tmp_path / 'write-failed.db'
        app = create_app(db, 'hold' if failed_state == 'CANCELED' else 'arrive', interval=.02)
        # Fail only the selected D event. A later REVIEW update is still possible.
        with sqlite3.connect(db) as conn:
            conn.execute(f"""CREATE TRIGGER fail_result BEFORE UPDATE ON navigation_commands
                             WHEN NEW.state='{failed_state}'
                             BEGIN SELECT RAISE(ABORT, 'write failure'); END""")
        async with TestClient(TestServer(app, host='127.0.0.1')) as client:
            await start(client, 'lost', 'S1')
            if failed_state == 'CANCELED':
                async with client.post(COMMANDS + '/lost/cancel') as response:
                    assert (await response.json())['state'] == 'CANCELING'
            await wait_for(client, 'lost', 'REVIEW')
            async with client.get(BASE + '/context') as response:
                context = await response.json()
                assert context['blocked_reason'] == 'review'
                assert not context['ready'] and not context['can_cancel']
            async with client.post(COMMANDS + '/lost/cancel') as response:
                if failed_state == 'CANCELED':
                    assert (await response.json())['state'] == 'REVIEW'
                else:
                    assert response.status == 409
                    assert (await response.json())['reason'] == 'cancel_unavailable'
            new = dict(command_id='next', waypoint_id='HOME', map_revision='classroom-example-01')
            async with client.post(COMMANDS, json=new) as response:
                assert response.status == 409
                assert (await response.json())['reason'] == 'not_ready'
        async with TestClient(TestServer(create_app(db), host='127.0.0.1')) as client:
            await wait_for(client, 'lost', 'REVIEW')

    asyncio.run(run())


def test_missing_id_offline_retirement_blocks_late_http_requests(tmp_path):
    from mission_manager.navigation_mock import create_app, main

    db = tmp_path / 'demo.db'
    args = ['--database', str(db), '--retire-missing', 'lost', '--reconciled']
    path = COMMANDS + '/lost'

    async def before():
        async with TestClient(TestServer(create_app(db), host='127.0.0.1')) as client:
            async with client.get(path) as response:
                assert response.status == 404
            async with client.post(path + '/retire') as response:
                assert response.status == 404
            with pytest.raises(SystemExit) as error:
                main(args)
            assert error.value.code == 2
            async with client.get(path) as response:
                assert response.status == 404

    async def after():
        async with TestClient(TestServer(create_app(db), host='127.0.0.1')) as client:
            late = dict(command_id='lost', waypoint_id='S1', map_revision='classroom-example-01')
            for method, url, payload in [('GET', path, None), ('POST', path + '/cancel', None),
                                         ('POST', COMMANDS, late)]:
                async with client.request(method, url, json=payload) as response:
                    assert response.status == 409
                    assert await response.json() == {'error': 'conflict', 'reason': 'retired_command'}
            await start(client, 'new', 'S1')

    asyncio.run(before())
    main(args)
    asyncio.run(after())

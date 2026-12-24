"""A/E HTTP seam on loopback with synthetic data, no ROS or hardware."""
import asyncio

import httpx
import pytest

from .control_transport import FieldTransport
from .navigation import FieldNavigation
from .server import serve, FieldSession
from .test_destinations import packet, EXTRA
from .test_navigation import Trial, FIVE, FakeDriver, Transport, initial_observation

CONTEXT = '/v1/navigation/context'
COMMANDS = '/v1/navigation/commands'


def client(port, token, *, mode='BENCH', revision='v'):
    transport = FieldTransport(port, token, mode=mode, revision=revision)
    return httpx.AsyncClient(base_url=transport.base_url, transport=transport, trust_env=False)


def test_client_five_stops_with_reconciled_synthetic_files(tmp_path):
    files, revision = packet(tmp_path/'packet', extra=EXTRA)
    nav = Transport()
    driver = FakeDriver()
    owner = FieldNavigation(tmp_path/'five.db', revision, files, nav, driver,
                            clock=lambda: 10.0)
    owner.step(initial_observation(10., revision, FIVE['HOME']))

    async def scenario(port, token):
        async with client(port, token, mode='REAL', revision=revision) as c:
            response = await c.get(CONTEXT)
            assert response.json()['waypoints'] == ['S1', 'S2', 'G1', 'G2']
            assert not response.json()['ready']
            assert 'authorization' not in response.request.headers
            assert token not in response.text
            body = dict(command_id='select-G2', waypoint_id='G2', map_revision=revision)
            assert (await c.post(COMMANDS, json=body)).status_code == 409
            owner.grant('select-G2', 'G2')
            assert (await c.get(CONTEXT)).json()['waypoints'] == ['G2']
            for change in ({'waypoint_id': 'G1'}, {'map_revision': 'old'}, {'command_id': 'X'}):
                assert (await c.post(COMMANDS, json=body | change)).status_code == 409
            receipt = (await c.post(COMMANDS, json=body)).json()
            assert receipt['state'] == 'ACCEPTED'
            assert (await c.post(COMMANDS, json=body)).json() == receipt
            assert (await c.get(COMMANDS + '/select-G2')).json() == receipt
            canceled = (await c.post(COMMANDS + '/select-G2/cancel')).json()
            assert canceled['state'] == 'CANCELING'
            assert (await c.post(COMMANDS + '/select-G2/cancel')).json() == canceled
            assert (await c.post(COMMANDS, json=body)).json() == canceled
            assert not nav.sent
    try:
        with serve(FieldSession(), navigation=owner) as session:
            asyncio.run(scenario(*session))
    finally:
        owner.close()


def test_mismatch_cannot_forward_even_a_permitted_command(tmp_path):
    trip = Trial(tmp_path/'five.db', FIVE)
    trip.app.grant('id', 'G1')

    async def scenario(port, token):
        body = dict(command_id='id', waypoint_id='G1', map_revision='v')
        for opts in ({'mode': 'REAL'}, {'revision': 'stale'}):
            async with client(port, token, **opts) as c:
                with pytest.raises(httpx.RequestError):
                    await c.post(COMMANDS, json=body)
        async with client(port, '0'*64) as c:
            with pytest.raises(httpx.RequestError):
                await c.get(CONTEXT)
        async with client(port, token) as c:
            for path in ('http://example.invalid' + CONTEXT, CONTEXT + '?x=1',
                         COMMANDS + '/a%2Fcancel', '/v1/run', COMMANDS + '/x/approve'):
                with pytest.raises(httpx.RequestError, match='route'):
                    await c.post(path)
            assert (await c.get(CONTEXT)).json()['ready']
    try:
        with serve(FieldSession(), navigation=trip.app) as session:
            asyncio.run(scenario(*session))
        assert trip.app.context()['active_command_id'] is None
    finally:
        trip.app.close()


@pytest.mark.parametrize('operation', ['submit', 'get', 'cancel'])
@pytest.mark.parametrize('change', ['mode', 'revision', 'new_token'])
def test_previous_handshake_cannot_authorize_a_changed_session(monkeypatch, operation, change):
    calls = []
    context = dict(mode='BENCH', map_revision='v', ready=False)
    token = 'e' * 64

    async def upstream(self, request):
        calls.append(request.url.path)
        if change == 'new_token' and len(calls) > 1:
            return httpx.Response(401)
        if request.url.path == CONTEXT:
            return httpx.Response(200, json=context)
        return httpx.Response(200, json={'state': 'ACCEPTED'})

    monkeypatch.setattr(httpx.AsyncHTTPTransport, 'handle_async_request', upstream)

    async def scenario():
        async with client(12345, token) as c:
            assert (await c.get(CONTEXT)).status_code == 200
            if change == 'mode':
                context['mode'] = 'REAL'
            elif change == 'revision':
                context['map_revision'] = 'next'
            with pytest.raises(httpx.RequestError):
                if operation == 'submit':
                    body = dict(command_id='id', waypoint_id='G1', map_revision='v')
                    await c.post(COMMANDS, json=body)
                elif operation == 'get':
                    await c.get(COMMANDS + '/id')
                else:
                    await c.post(COMMANDS + '/id/cancel')
            assert calls == [CONTEXT, CONTEXT]

    asyncio.run(scenario())


@pytest.mark.parametrize('operation', ['submit', 'cancel'])
def test_lost_reply_is_not_retried_or_exposed(monkeypatch, operation):
    calls = []
    token = 'd' * 64

    async def upstream(self, request):
        calls.append(request.url.path)
        assert request.headers['authorization'] == 'Bearer ' + token
        if request.url.path == CONTEXT:
            # A busy owner is still reachable for cancellation and receipt replay.
            return httpx.Response(200, json=dict(mode='BENCH', map_revision='v', ready=False))
        raise httpx.ReadTimeout('reply unavailable ' + token, request=request)

    monkeypatch.setattr(httpx.AsyncHTTPTransport, 'handle_async_request', upstream)

    async def scenario():
        async with client(12345, token) as c:
            with pytest.raises(httpx.RequestError) as error:
                if operation == 'submit':
                    body = dict(command_id='id', waypoint_id='G1', map_revision='v')
                    await c.post(COMMANDS, json=body)
                else:
                    await c.post(COMMANDS + '/id/cancel')
            path = COMMANDS if operation == 'submit' else COMMANDS + '/id/cancel'
            assert calls == [CONTEXT, path]
            assert 'authorization' not in error.value.request.headers
            assert token not in str(error.value)
            assert error.value.__context__ is None

    asyncio.run(scenario())

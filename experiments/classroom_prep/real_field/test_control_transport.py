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
            assert (await c.post(COMMANDS + '/select-G2/cancel')).json()['state'] == 'CANCELING'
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

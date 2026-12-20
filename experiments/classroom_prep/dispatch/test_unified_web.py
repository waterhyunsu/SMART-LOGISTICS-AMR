"""E's logistics API and the future navigation caller share one isolated A/D MOCK."""
import asyncio
import os
from pathlib import Path

import pytest


CONTEXT = '/v1/navigation/context'
COMMANDS = '/v1/navigation/commands'


@pytest.mark.parametrize('first', ['navigation', 'logistics', 'race'])
def test_unified_web_exclusion(isolated_mock, tmp_path, monkeypatch, first):
    if os.getenv('MOVEIT_WEB_TEST') == '1':
        import httpx
    else:
        pytest.importorskip('fastapi', minversion='0.110')
        httpx = pytest.importorskip('httpx', minversion='0.27')
    monkeypatch.setenv('WEB_CONTROL_NO_APP', '1')
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[3] / 'web_control'))

    from aiohttp.test_utils import TestClient, TestServer
    from app.http_mission import HttpMissionClient
    from app.main import BASE_DIR, create_app
    from experiments.classroom_prep.dispatch.unified_mock import unified_app

    async def trial():
        with unified_app(tmp_path / 'a.sqlite', scenario='hold') as app:
            async with TestClient(TestServer(app, host='127.0.0.1')) as http:
                async with asyncio.timeout(8):
                    while True:
                        context = await (await http.get(CONTEXT)).json()
                        if context['ready']:
                            break
                        await asyncio.sleep(.05)
                assert context['mode'] == 'MOCK'
                client = HttpMissionClient(str(http.make_url('/')),
                                           transport=httpx.AsyncHTTPTransport(trust_env=False))
                web = create_app(db_path=tmp_path / 'e.sqlite', client=client, run_mode='MOCK',
                                 waypoints_file=BASE_DIR / 'config/waypoints.json', map_file='')
                async with web.router.lifespan_context(web), httpx.AsyncClient(
                    transport=httpx.ASGITransport(app=web), base_url='http://test', trust_env=False
                ) as e:
                    await check(http, e, context['map_revision'])

    async def check(http, e, revision):
        # E has no /navigate proxy yet. Submit navigation directly to the same A port.
        command = dict(command_id='A1', waypoint_id='S1', map_revision=revision)
        if first == 'navigation':
            move = await http.post(COMMANDS, json=command)

        job = await e.post('/api/job-requests', json={'pickup': 'PICKUP_1', 'dropoff': 'DROP_1'})
        assert job.status_code == 201 and job.json()['status'] == 'ACCEPTED'
        mission = {'mission_id': job.json()['mission_id']}
        if first == 'race':
            run, move = await asyncio.gather(e.post('/api/mission/run', json=mission),
                                             http.post(COMMANDS, json=command))
        else:
            run = await e.post('/api/mission/run', json=mission)
            if first == 'logistics':
                move = await http.post(COMMANDS, json=command)

        assert run.status_code == 200
        if first != 'race':
            assert move.status == (200 if first == 'navigation' else 409)
        receipt = await move.json()
        context = await (await http.get(CONTEXT)).json()
        state = (await e.get('/api/state')).json()['a_state']
        if move.status == 200:
            assert receipt['state'] == 'ACCEPTED' and context['active_command_id'] == 'A1'
            assert run.json() == dict(mission, outcome='rejected', reason='owner_busy')
            assert state['run_authorized'] is False
        else:
            assert move.status == 409 and receipt == dict(error='conflict', reason='owner_busy')
            assert run.json()['outcome'] == 'accepted' and state['run_authorized'] is True
            assert context['active_command_id'] is None

        # D may advance the state between reads. The command's goal identity must not change.
        for response in (await http.get(COMMANDS + '/A1'), await http.post(COMMANDS, json=command)):
            assert response.status == move.status
            result = await response.json()
            if move.status == 200:
                assert result['command_id'] == 'A1' and result['goal_uuid'] == receipt['goal_uuid']
            else:
                assert result == receipt

    asyncio.run(trial())

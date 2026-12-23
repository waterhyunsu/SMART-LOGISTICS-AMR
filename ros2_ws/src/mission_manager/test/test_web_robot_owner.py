"""Real A WebMission and #50 on a shared ledger, synthetic D, no live navigation."""
import asyncio
from contextlib import closing
from types import SimpleNamespace

import pytest
from aiohttp.test_utils import TestClient, TestServer

from mission_manager.navigation_commands import NavigationError
from mission_manager.node import NavigationObservation
from mission_manager.persistence import RecoveryPending
from mission_manager.web_gateway import WebMission, make_app
from test_dds import endpoints, until
from test_robot_owner import ledger, submit, BUSY, MAP


@pytest.mark.parametrize('route', [('S4', 'G8', 'HOME'), ('S4', 'HOME')])
def test_shared_http_paths_hold_all_the_way_to_home(tmp_path, endpoints, route):
    manager, _, executor, optimizer = endpoints
    moves, runs = [], []
    service = SimpleNamespace(service_is_ready=lambda: True)
    nav = SimpleNamespace(dispatch_client=service, lookup_client=service,
                          dispatch=lambda goal: runs.append(goal) or True)
    commands = ledger(tmp_path / 'nav.db', moves)
    bridge = WebMission(manager, nav, 'r1', {'HOME', 'S4', 'G8'}, commands=commands)
    mid = dict(mission_id=manager.state.mission_id)

    async def scenario():
        async with TestClient(TestServer(make_app(bridge), host='127.0.0.1')) as client:
            async def post(path, data):
                async with client.post('/v1/' + path, json=data) as res:
                    assert res.status == 200, await res.text()
                    return await res.json()

            await post('jobs', dict(mid, job_id='bag', pickup='S4', dropoff=route[1]))
            until(lambda: manager.plan_status == 'applied', executor, optimizer)
            await post('navigation/commands', dict(command_id='A', waypoint_id='S1', map_revision=MAP))
            assert await post('run', mid) == BUSY
            bridge.advance()
            assert not runs and not bridge.authorized
            assert commands.report(moves[0], 1, 'ACCEPTED')
            assert commands.report(moves[0], 2, 'SUCCEEDED', nav2_error_code=0)
            assert (await post('run', mid))['outcome'] == 'accepted'
            assert (await post('run', mid))['outcome'] == 'accepted'
            for i, waypoint in enumerate(route):
                assert commands.context()['blocked_reason'] == 'owner_busy'
                bridge.advance()
                goal = runs[i]
                assert goal.waypoint_id == waypoint
                with pytest.raises(NavigationError, match='owner_busy'):
                    submit(commands, 'moving-' + waypoint)
                assert manager.handle_navigation_observation(goal, NavigationObservation.ARRIVED)
                if goal.step_id:
                    with pytest.raises(NavigationError, match='owner_busy'):
                        submit(commands, 'waiting-' + waypoint)
                    handoff = dict(mid, step_id=goal.step_id, event_id=waypoint)
                    assert (await post('handoffs', handoff))['outcome'] == 'accepted'
            bridge.advance()
            assert manager.mission_status == 'completed' and not bridge.authorized
            assert len(runs) == len(route) and len(moves) == 1
            assert submit(commands, 'new')['state'] == 'ACCEPTED'

    with closing(commands):
        asyncio.run(scenario())


def test_lost_approval_keeps_owner_and_no_resume_without_ownership(tmp_path):
    from test_web_gateway import ready_bridge

    with closing(ledger(tmp_path / 'nav.db', [])) as commands:
        local, services, sends = ready_bridge()
        web = WebMission(local.manager, local.navigation, 'r', {'HOME'}, commands=commands)
        with pytest.raises(RecoveryPending):
            web.resume('m', 'stale')
        assert web.run('m')['outcome'] == 'accepted'
        services['dispatch'] = False
        web.advance()
        assert not web.authorized and not sends
        with pytest.raises(NavigationError, match='owner_busy'):
            submit(commands)
        services['dispatch'] = True
        assert web.run('m')['outcome'] == 'accepted'
        # Simulate losing the persisted proof. The advance timer cannot send.
        assert commands.release_logistics(commands.logistics_claim()['token'])
        submit(commands, 'B')
        web.advance()
        assert not web.authorized and not sends


def test_shared_ledger_rechecks_approval_when_web_manager_is_still_ready(tmp_path):
    from test_web_gateway import ready_bridge
    from mission_manager.navigation_commands import Conditions

    with closing(ledger(tmp_path / 'nav.db', [])) as commands:
        local, _, sends = ready_bridge()
        web = WebMission(local.manager, local.navigation, 'r', {'HOME'}, commands=commands)
        assert web.run('m')['outcome'] == 'accepted'
        trusted = commands._sample
        commands._sample = Conditions
        web.advance()
        assert not web.authorized and not sends
        commands._sample = trusted
        assert web.run('m')['outcome'] == 'rejected'
        assert not sends and commands.logistics_claim()


def test_lost_readiness_blocks_new_handoff_but_allows_receipt_lookup(tmp_path, endpoints):
    from mission_manager.navigation_commands import Conditions

    manager, _, executor, optimizer = endpoints
    sends = []
    service = SimpleNamespace(service_is_ready=lambda: True)
    nav = SimpleNamespace(dispatch_client=service, lookup_client=service,
                          dispatch=lambda goal: sends.append(goal) or True)
    with closing(ledger(tmp_path / 'nav.db', [])) as commands:
        web = WebMission(manager, nav, 'r1', {'HOME', 'S4'}, commands=commands)
        mid = manager.state.mission_id
        web.register(mid, 'bag', 'S4', 'HOME')
        until(lambda: manager.plan_status == 'applied', executor, optimizer)
        assert web.run(mid)['outcome'] == 'accepted'
        web.advance()
        pickup, = sends
        assert manager.handle_navigation_observation(pickup, NavigationObservation.ARRIVED)
        assert web.handoff(mid, pickup.step_id, 'pickup')['outcome'] == 'accepted'
        web.advance()
        dropoff = sends[1]
        assert manager.handle_navigation_observation(dropoff, NavigationObservation.ARRIVED)
        assert web.snapshot()['waiting_confirmation']
        trusted = commands._sample
        commands._sample = Conditions
        with pytest.raises(RecoveryPending):
            web.register(mid, 'unconfirmed', 'S4', 'HOME')
        with pytest.raises(RecoveryPending):
            web.handoff(mid, dropoff.step_id, 'blocked')
        commands._sample = trusted
        assert web.register(mid, 'bag', 'S4', 'HOME')['outcome'] == 'accepted'
        with pytest.raises(RecoveryPending):
            web.register(mid, 'unconfirmed', 'S4', 'HOME')
        assert 'unconfirmed-PICKUP' not in manager.state.steps
        assert web.handoff(mid, pickup.step_id, 'pickup')['outcome'] == 'accepted'
        state = web.snapshot()
        assert not state['ready'] and not state['run_authorized']
        assert not state['waiting_confirmation'] and state['recovery_required']
        assert state['recovery_reason'] == 'readiness_lost'
        assert 'blocked' not in manager.state.handoff_results
        assert commands.logistics_claim()

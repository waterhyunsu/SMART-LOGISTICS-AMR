"""Loopback A ledger with synthetic logistics, D, odometry and Nav2 in one process."""
import asyncio

import pytest


NAV = '/v1/navigation/commands'
CONTEXT = '/v1/navigation/context'


async def read(http, path):
    async with http.get(path) as response:
        assert response.status == 200, await response.text()
        return await response.json()


async def post(http, path, payload=None, status=200):
    async with http.post(path, json=payload) as response:
        assert response.status == status, await response.text()
        return await response.json()


async def until(http, path, predicate):
    async with asyncio.timeout(9):
        while not predicate(response := await read(http, path)):
            await asyncio.sleep(.02)
        return response


@pytest.mark.parametrize('mode', ['arrive', 'lost-result', 'hold', 'interrupt'])
def test_integrated_ownership(isolated_mock, tmp_path, mode):
    from aiohttp.test_utils import TestClient, TestServer
    from experiments.classroom_prep.dispatch.unified_mock import COUNTS, unified_app

    db = tmp_path / 'a.sqlite'

    async def trial():
        scenario = 'hold' if mode == 'interrupt' else mode
        with unified_app(db, scenario=scenario, delay=.25, result_timeout=1.7) as app:
            async with TestClient(TestServer(app, host='127.0.0.1')) as http:
                state = await read(http, '/v1/state')
                mission = {'mission_id': state['mission_id']}
                await post(http, '/v1/jobs', dict(mission, job_id='job',
                                                  pickup='PICKUP_1', dropoff='DROP_1'))
                before = await until(http, CONTEXT, lambda c: c['ready'])
                assert state['source'] == before['mode'] == 'MOCK'
                cmd = dict(command_id='s1', waypoint_id='S1', map_revision=before['map_revision'])
                bad = dict(cmd, command_id='old', map_revision='classroom-example-01')
                assert (await post(http, NAV, bad, 409))['reason'] == 'unknown_stop_or_map'
                assert app[COUNTS]['sends'] == 0
                r = await post(http, NAV, cmd)
                assert r['state'] == 'ACCEPTED'
                await until(http, CONTEXT, lambda c: c['can_cancel'])
                assert (await post(http, NAV, cmd))['goal_uuid'] == r['goal_uuid']
                assert (await post(http, '/v1/run', mission))['reason'] == 'owner_busy'
                assert app[COUNTS]['sends'] == 1
                if mode == 'interrupt':
                    return

                if mode == 'arrive':
                    await until(http, NAV + '/s1', lambda r: r['state'] == 'ARRIVED')
                    pose = (await read(http, CONTEXT))['current_pose']
                    assert pose != before['current_pose']
                    robot = (await read(http, '/v1/state'))['robot']
                    assert (robot['x'], robot['y'], robot['at']) == (pose['x_m'], pose['y_m'], 'S1')
                    # A repeat lookup succeeds. A *new* request to the current stop cannot move.
                    assert (await post(http, NAV, cmd))['goal_uuid'] == r['goal_uuid']
                    same = dict(cmd, command_id='same-stop')
                    assert (await post(http, NAV, same, 409))['reason'] == 'not_ready'
                    assert app[COUNTS]['sends'] == 1
                    home = dict(cmd, command_id='back', waypoint_id='HOME')
                    assert (await post(http, NAV, home))['goal_uuid'] != r['goal_uuid']
                    await until(http, NAV + '/back', lambda r: r['state'] == 'ARRIVED')
                    assert (await read(http, CONTEXT))['current_pose'] == before['current_pose']
                    await post(http, NAV, same, 409)  # a refused ID never turns into a dispatch
                    assert app[COUNTS]['sends'] == 2
                    assert (await post(http, '/v1/run', mission))['outcome'] == 'accepted'
                    return

                if mode == 'hold':
                    for _ in range(2):
                        assert (await post(http, NAV + '/s1/cancel'))['state'] == 'CANCELING'
                    assert (await post(http, '/v1/run', mission))['reason'] == 'owner_busy'
                    expected = 'CANCELED'
                else:
                    # No HTTP poll, D completed the goal but lost its final report.
                    await asyncio.sleep(2)
                    assert app[COUNTS]['dropped'] == 1
                    expected = 'REVIEW'
                    assert (await read(http, NAV + '/s1'))['state'] == expected
                    assert (await read(http, '/v1/state'))['recovery_reason'] == 'result_timeout'
                    assert not (await read(http, '/v1/state'))['robot']['at']
                await until(http, NAV + '/s1', lambda r: r['state'] == expected)
                assert (await post(http, NAV, cmd))['state'] == expected
                assert not (await read(http, CONTEXT))['ready']
                assert (await post(http, '/v1/run', mission))['reason'] == 'owner_busy'
                await post(http, NAV, dict(cmd, command_id='other'), 409)
                assert app[COUNTS]['cancels'] == int(mode == 'hold')
                assert app[COUNTS]['sends'] == 1

    async def reopen():
        with unified_app(db) as app:
            async with TestClient(TestServer(app, host='127.0.0.1')) as http:
                assert (await read(http, NAV + '/s1'))['state'] == 'REVIEW'
                assert (await read(http, CONTEXT))['blocked_reason'] == 'review'
                assert (await read(http, CONTEXT))['current_pose'] is None
                assert (await read(http, '/v1/state')).get('robot') is None
                assert (await read(http, '/v1/state'))['recovery_reason'] == 'restart'
                assert app[COUNTS]['sends'] == 0

    asyncio.run(trial())
    if mode in ('interrupt', 'lost-result'):
        asyncio.run(reopen())


def test_classroom_route_and_cargo(isolated_mock, tmp_path):
    from aiohttp.test_utils import TestClient, TestServer
    from experiments.classroom_prep.dispatch.unified_mock import COUNTS, unified_app
    from experiments.classroom_prep.operator.combined_mock import LOGISTICS

    async def trial():
        with unified_app(tmp_path / 'room.sqlite', classroom=True, delay=.2) as app:
            async with TestClient(TestServer(app, host='127.0.0.1')) as http:
                ready = await until(http, CONTEXT, lambda c: c['ready'])
                assert ready['waypoints'] == ['S1', 'S2', 'G1', 'G2', 'HOME']
                cmd = dict(command_id='test', waypoint_id='S2', map_revision=ready['map_revision'])
                for slot, value in ((1, True), (2, None)):
                    app[LOGISTICS].set_sensor(slot, value)
                    assert not (await read(http, CONTEXT))['ready']
                    blocked = dict(cmd, command_id=f'cargo{slot}')
                    assert (await post(http, NAV, blocked, 409))['reason'] == 'not_ready'
                    app[LOGISTICS].set_sensor(slot, False)
                    await post(http, NAV, blocked, 409)
                assert app[COUNTS]['sends'] == 0
                for stop in ('S2', 'G1', 'G2', 'S1', 'HOME'):
                    await post(http, NAV, dict(cmd, command_id=stop, waypoint_id=stop))
                    await until(http, NAV + '/' + stop, lambda r: r['state'] == 'ARRIVED')
                    robot = (await read(http, '/v1/state'))['robot']
                    pose = (await read(http, CONTEXT))['current_pose']
                    assert (robot['x'], robot['y'], robot['at']) == (pose['x_m'], pose['y_m'], stop)
                assert app[COUNTS]['sends'] == 5
                mission = {'mission_id': (await read(http, '/v1/state'))['mission_id']}
                await post(http, '/v1/jobs', dict(mission, job_id='two', pickup='S2', dropoff='G2'))
                assert (await post(http, '/v1/run', mission))['outcome'] == 'accepted'
                state = await until(http, '/v1/state', lambda s: s['waiting_confirmation'])
                pose = (await read(http, CONTEXT))['current_pose']
                assert state['robot']['at'] == 'S2'
                assert (state['robot']['x'], state['robot']['y']) == (pose['x_m'], pose['y_m'])

    asyncio.run(trial())


def test_refuse_external_discovery(isolated_mock, monkeypatch, tmp_path):
    from experiments.classroom_prep.dispatch.unified_mock import unified_app
    import rclpy
    monkeypatch.setenv('ROS_STATIC_PEERS', 'external')
    db = tmp_path / 'never.sqlite'
    with pytest.raises(RuntimeError, match='isolated'), unified_app(db):
        pytest.fail('server must not start')
    assert not rclpy.ok() and not db.exists()


@pytest.mark.parametrize('fault', ['reservation', 'bag'])
def test_d_rechecks_ownership_before_send(isolated_mock, tmp_path, monkeypatch, fault):
    from experiments.classroom_prep.operator.combined_mock import LOGISTICS
    from aiohttp.test_utils import TestClient, TestServer
    from experiments.classroom_prep.dispatch.unified_mock import COUNTS, unified_app
    from mission_manager.no_load_bridge import NoLoadBridge

    # Invalidate A's receipt after queueing but before D tries to send the goal.
    original = NoLoadBridge.permits_dispatch

    def revoke(bridge, target, revision):
        assert original(bridge, target, revision)
        if fault == 'reservation':
            bridge.commands.require_review(bridge._exchange.ticket)
        else:
            logistics.set_sensor(1, True)
        return original(bridge, target, revision)

    monkeypatch.setattr(NoLoadBridge, 'permits_dispatch', revoke)

    async def trial():
        nonlocal logistics
        with unified_app(tmp_path / 'ledger.sqlite') as app:
            logistics = app[LOGISTICS]
            async with TestClient(TestServer(app, host='127.0.0.1')) as http:
                ready = await until(http, CONTEXT, lambda c: c['ready'])
                cmd = dict(command_id='stale', waypoint_id='S1', map_revision=ready['map_revision'])
                assert (await post(http, NAV, cmd))['state'] == 'ACCEPTED'
                await until(http, NAV + '/stale', lambda r: r['state'] == 'REVIEW')
                assert app[COUNTS]['sends'] == 0

    logistics = None
    asyncio.run(trial())


def test_logistics_latches_stale_pose(isolated_mock, tmp_path, monkeypatch):
    from aiohttp.test_utils import TestClient, TestServer
    from experiments.classroom_prep.dispatch import synthetic_motion
    from experiments.classroom_prep.operator.combined_mock import LOGISTICS
    from experiments.classroom_prep.dispatch.unified_mock import COUNTS, unified_app

    async def trial():
        with unified_app(tmp_path / 'ledger.sqlite') as app:
            async with TestClient(TestServer(app, host='127.0.0.1')) as http:
                ready = await until(http, CONTEXT, lambda c: c['ready'])
                mission = {'mission_id': (await read(http, '/v1/state'))['mission_id']}
                await post(http, '/v1/jobs', dict(mission, job_id='bag',
                                                  pickup='PICKUP_1', dropoff='DROP_1'))
                assert (await post(http, '/v1/run', mission))['outcome'] == 'accepted'
                await until(http, '/v1/state', lambda s: s['current_goal'])

                # Age only the synthetic pose. Keep A's clock and D's executor running.
                clock = synthetic_motion.monotonic
                with monkeypatch.context() as fault:
                    fault.setattr(synthetic_motion, 'monotonic', lambda: clock() - 2)
                    await until(http, CONTEXT, lambda c: c['current_pose'] is None)
                    held = await until(http, '/v1/state', lambda s: s['recovery_required'])
                    assert not held['ready'] and not held['run_authorized']
                    assert held['recovery_reason'] == 'readiness_lost'
                    assert held.get('robot') is None  # no stale coordinates on either screen
                    frozen = dict(app[LOGISTICS].robot)

                recovered = await until(http, CONTEXT, lambda c: c['current_pose'] is not None)
                assert recovered['blocked_reason'] == 'owner_busy'
                assert (await post(http, '/v1/run', mission))['outcome'] == 'rejected'
                cmd = dict(command_id='s1', waypoint_id='S1', map_revision=ready['map_revision'])
                assert (await post(http, NAV, cmd, 409))['reason'] == 'owner_busy'
                after = await read(http, '/v1/state')
                assert after['recovery_required'] and not after['ready'] and not after['run_authorized']
                assert after['recovery_reason'] == 'readiness_lost'
                assert app[LOGISTICS].robot == frozen
                assert (after['robot']['x'], after['robot']['y']) == (frozen['x'], frozen['y'])
                assert app[COUNTS]['sends'] == 0

    asyncio.run(trial())

"""Exercise E's JSON wire contract with real A state and the DDS optimizer fixture."""
import asyncio
from types import SimpleNamespace

import pytest
from aiohttp.test_utils import TestClient, TestServer

from test_dds import endpoints, until
from mission_manager.node import NavigationObservation


def test_web_order_waits_for_run_and_two_distinct_handoffs(endpoints):
    from mission_manager.web_gateway import WebMission, make_app

    manager, _, executor, optimizer = endpoints
    sends = []
    service = SimpleNamespace(service_is_ready=lambda: True)
    nav = SimpleNamespace(dispatch_client=service, lookup_client=service,
                          dispatch=lambda goal: sends.append(goal) or True)
    bridge = WebMission(manager, nav, 'r1', {'HOME', 'S4', 'G8'})

    async def scenario():
        async with TestClient(TestServer(make_app(bridge))) as client:
            async def post(path, payload, status=200):
                response = await client.post('/v1/' + path, json=payload)
                assert response.status == status, await response.text()
                return await response.json()

            async def snapshot():
                return await (await client.get('/v1/state')).json()

            mission = {'mission_id': (await snapshot())['mission_id']}
            res = await client.post('/v1/jobs', json={'job_id': 'bag1'})
            assert res.status == 422
            order = dict(mission, job_id='bag1', pickup='S4', dropoff='G8')
            assert (await post('run', mission))['outcome'] == 'rejected'
            await post('jobs', dict(order, dropoff='MISSING'), 422)
            await post('jobs', dict(order, mission_id='old'), 409)
            assert (await snapshot())['steps'] == []
            assert await post('jobs', order) == await post('jobs', order)
            await post('jobs', dict(order, pickup='HOME'), 409)
            until(lambda: manager.plan_status == 'applied', executor, optimizer)
            bridge.advance()
            state = await snapshot()
            assert sends == [] and not state['run_authorized'] and not state['handoff_requires_run']
            assert manager.state.latest_request_id == 1
            service.service_is_ready = lambda: False
            assert (await post('run', mission))['outcome'] == 'rejected'
            bridge.advance()
            assert sends == []
            service.service_is_ready = lambda: True
            assert (await post('run', mission))['outcome'] == 'accepted'
            assert (await post('run', mission))['outcome'] == 'accepted'
            for index, waypoint in enumerate(('S4', 'G8', 'HOME'), 1):
                bridge.advance()
                goal = sends[-1]
                assert goal.waypoint_id == waypoint and len(sends) == index
                if goal.step_id:
                    early = dict(mission, step_id=goal.step_id, event_id=f'early-{index}')
                    assert (await post('handoffs', early))['outcome'] == 'rejected'
                assert manager.handle_navigation_observation(goal, NavigationObservation.ARRIVED)
                if goal.step_id is None:
                    break
                event = dict(mission, step_id=goal.step_id, event_id=f'load-{index}')
                state = await snapshot()
                assert state['waiting_confirmation'] and state['current_goal']['waypoint_id'] == waypoint
                assert state['steps'][index-1]['kind'] == ('PICKUP' if index == 1 else 'DROPOFF')
                bridge.advance()
                assert len(sends) == index
                assert (await post('handoffs', event))['outcome'] == 'accepted'
                assert (await post('handoffs', event))['outcome'] == 'accepted'
                assert (await post('handoffs', dict(event, step_id='different')))['outcome'] == 'conflict'
            assert (await snapshot())['mission_status'] == 'completed'
            assert (await post('run', mission))['outcome'] == 'rejected'
            assert (await post('jobs', order))['job_id'] == 'bag1'

    asyncio.run(scenario())



def test_restart_recovers_ack_and_holds_new_operator_requests(tmp_path):
    from mission_manager.web_gateway import WebMission, make_app
    from test_contract import mock_optimizer
    from test_recovery_integration import manager

    db = tmp_path / 'mission.sqlite'
    service = SimpleNamespace(service_is_ready=lambda: True)
    nav = SimpleNamespace(dispatch_client=service, lookup_client=service)
    with manager(db) as node:
        bridge = WebMission(node, nav, 'r1', {'HOME', 'S4', 'G8'})
        mid = node.state.mission_id
        bridge.register(mid, 'bag', 'S4', 'G8')
        assert node.state.apply(mock_optimizer(node.request))
        # Claim after a fresh open discards the in-flight optimizer request.
    with manager(db) as node:
        bridge = WebMission(node, nav, 'r1', {'HOME', 'S4', 'G8'})
        step = node.claim_next_goal().step_id
        assert node.arrive(step)
        assert bridge.handoff(mid, step, 'loaded')['outcome'] == 'accepted'
        next_goal = node.claim_next_goal()
        assert next_goal.waypoint_id == 'G8'
        assert node.arrive(next_goal.step_id)

    with manager(db) as node:
        bridge = WebMission(node, nav, 'r1', {'HOME', 'S4', 'G8'})

        async def retry():
            async with TestClient(TestServer(make_app(bridge))) as client:
                state = await (await client.get('/v1/state')).json()
                assert state['recovery_required'] and not state['waiting_confirmation']
                for path, data, status, field, value in [
                    ('jobs', {'job_id': 'bag', 'pickup': 'S4', 'dropoff': 'G8'},
                     200, 'outcome', 'accepted'),
                    ('jobs', {'job_id': 'new', 'pickup': 'S4', 'dropoff': 'G8'},
                     409, 'error', 'recovery_pending'),
                    ('handoffs', {'event_id': 'loaded', 'step_id': step}, 200, 'outcome', 'accepted'),
                    ('handoffs', {'event_id': 'unload', 'step_id': next_goal.step_id},
                     409, 'error', 'recovery_pending'),
                    ('run', {}, 409, 'error', 'recovery_pending'),
                ]:
                    res = await client.post('/v1/' + path, json=dict(data, mission_id=mid))
                    assert res.status == status and (await res.json())[field] == value
                assert node.state.completed == {step} and node.current_goal() == next_goal

                # D confirms arrival after restart; this cannot approve an operator handoff.
                check = node.begin_recovery_check()
                assert node.handle_recovery_observation(check, NavigationObservation.ARRIVED)
                state = await (await client.get('/v1/state')).json()
                assert state['waiting_confirmation'] and not state['recovery_required']
                assert not state['run_authorized'] and state['handoff_requires_run']
                unload = dict(mission_id=mid, step_id=next_goal.step_id, event_id='unload')
                pending = await client.post('/v1/handoffs', json=unload)
                assert pending.status == 409 and (await pending.json())['error'] == 'recovery_pending'
                assert 'unload' not in node.state.handoff_results
                assert node.state.completed == {step} and node.current_goal() == next_goal
                for event_step, outcome in [(step, 'accepted'), (next_goal.step_id, 'conflict')]:
                    replay = await client.post('/v1/handoffs', json=dict(
                        mission_id=mid, step_id=event_step, event_id='loaded'))
                    assert replay.status == 200 and (await replay.json())['outcome'] == outcome
                bridge.ready = lambda: True  # Isolated test has no live optimizer or dispatcher.
                authorized = await client.post('/v1/run', json={'mission_id': mid})
                assert authorized.status == 200 and (await authorized.json())['outcome'] == 'accepted'
                assert not (await (await client.get('/v1/state')).json())['handoff_requires_run']
                for _ in range(2):
                    confirmed = await client.post('/v1/handoffs', json=unload)
                    assert confirmed.status == 200 and (await confirmed.json())['outcome'] == 'accepted'
                assert node.state.work_completed and len(node.state.handoff_results) == 2

        asyncio.run(retry())


def test_gateway_checks_bound_goal_during_recovery_without_authorizing_run(monkeypatch):
    from mission_manager import web_gateway

    clock = [10.0]
    monkeypatch.setattr(web_gateway, 'monotonic', lambda: clock[0])
    state = SimpleNamespace(recovery_required=True, nav_goal_id='stored-uuid',
                            waiting=True, cost_revision='r1')
    manager = SimpleNamespace(state=state, mission_status='recovery_required')
    service = SimpleNamespace(service_is_ready=lambda: False)
    checks = []
    navigation = SimpleNamespace(lookup_client=service, lookup=lambda: checks.append(state.nav_goal_id))
    bridge = web_gateway.WebMission(manager, navigation, 'r1', {'HOME', 'G8'})
    bridge.authorized = True

    bridge.advance()
    assert checks == [] and not bridge.authorized

    service.service_is_ready = lambda: True
    bridge.advance()
    bridge.advance()
    assert checks == ['stored-uuid']

    # An inconclusive observation leaves recovery required.
    clock[0] += web_gateway.RECOVERY_LOOKUP_INTERVAL_SEC
    bridge.advance()
    assert checks == ['stored-uuid', 'stored-uuid'] and not bridge.authorized

    # D later confirms arrival. The operator must authorize execution again.
    state.recovery_required = False
    manager.mission_status = 'active'
    clock[0] += web_gateway.RECOVERY_LOOKUP_INTERVAL_SEC
    bridge.advance()
    assert len(checks) == 2 and not bridge.authorized


def airport_bridge(node, sends):
    from mission_manager.web_gateway import WebMission

    service = SimpleNamespace(service_is_ready=lambda: True)
    nav = SimpleNamespace(dispatch_client=service, lookup_client=service,
                          dispatch=lambda goal: sends.append(goal) or True)
    return WebMission(node, nav, 'r1', {'HOME', 'S1', 'S2', 'G1', 'G2'})


@pytest.mark.parametrize('endpoints', [1], indirect=True)
def test_two_web_orders_and_third_during_delivery(endpoints):
    from mission_manager.web_gateway import InputConflict

    node, server, executor, optimizer = endpoints
    sends = []
    web = airport_bridge(node, sends)
    mid = node.state.mission_id
    web.register(mid, 'A', 'S1', 'G2')
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    web.register(mid, 'B', 'S1', 'G1')
    assert web.run(mid)['outcome'] == 'rejected'  # v1 omits B
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    assert web.run(mid)['outcome'] == 'accepted'
    for index, point in enumerate(['S1', 'G2', 'S2', 'G1', 'S1', 'G1', 'HOME']):
        web.advance()
        goal = node.current_goal()
        assert goal.waypoint_id == point and len(sends) == index + 1
        if point == 'G2':
            server.overrides['ordered_step_ids'] = [
                'C-PICKUP', 'C-DROPOFF', 'B-PICKUP', 'B-DROPOFF']
            added = web.register(mid, 'C', 'S2', 'G1')
            assert web.register(mid, 'C', 'S2', 'G1') == added
            with pytest.raises(InputConflict):
                web.register(mid, 'C', 'S1', 'G1')
            until(lambda: node.plan_status == 'deferred', executor, optimizer)
            assert len(server.requests) == 3
            assert server.requests[-1].start_waypoint_id == 'G2'
            assert node.current_goal() == goal and node.state.active_version == 2
            assert node.state.order == ['B-PICKUP', 'B-DROPOFF']
        if point == 'HOME':
            with pytest.raises(InputConflict):
                web.register(mid, 'extra', 'S1', 'G1')
        assert node.handle_navigation_observation(goal, NavigationObservation.ARRIVED)
        if goal.step_id:
            web.advance()
            assert node.current_goal() == goal and len(sends) == index + 1
            assert node.state.active_version == (2 if index <= 1 else 3)
            for _ in range(2):
                assert web.handoff(mid, goal.step_id, str(index))['outcome'] == 'accepted'
            assert node.state.active_version == (2 if index == 0 else 3)
    assert web.snapshot()['mission_status'] == 'completed'
    assert len(node.state.handoff_results) == 6
    assert web.register(mid, 'A', 'S1', 'G2')['outcome'] == 'accepted'
    with pytest.raises(InputConflict):
        web.register(mid, 'new', 'S1', 'G1')


def test_unplanned_order_blocks_stale_dispatch_and_retries_from_handoff(endpoints):
    node, server, executor, optimizer = endpoints
    sends = []
    web = airport_bridge(node, sends)
    mid = node.state.mission_id
    web.register(mid, 'A', 'S1', 'G2')
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    assert web.run(mid)['outcome'] == 'accepted'
    web.advance()
    server.overrides['success'] = False
    web.register(mid, 'B', 'S2', 'G1')
    until(lambda: node.plan_status == 'rejected', executor, optimizer)
    assert node.arrive('A-PICKUP')
    web.handoff(mid, 'A-PICKUP', 'load')
    web.advance()
    assert len(sends) == 1 and not web.snapshot()['run_authorized']
    server.overrides.clear()
    assert web.run(mid)['outcome'] == 'rejected'
    assert node.request.start_waypoint_id == 'S1'
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    assert web.run(mid)['outcome'] == 'accepted'
    web.advance()
    assert sends[-1].waypoint_id == 'G2'


def test_optimizer_limit_precedes_registration(endpoints):
    from mission_manager.web_gateway import InputConflict

    node, _, _, _ = endpoints
    web = airport_bridge(node, [])
    mid = node.state.mission_id
    for i in range(4):
        web.register(mid, str(i), 'S1', 'G1')
    with pytest.raises(InputConflict):
        web.register(mid, 'overflow', 'S2', 'G2')
    assert len(node.state.steps) == 8 and node.state.latest_request_id == 4


def test_restart_after_handoff_before_replan_does_not_resume_partial_route(tmp_path):
    from test_contract import mock_optimizer
    from test_recovery_integration import manager

    db = tmp_path / 'partial.sqlite'
    with manager(db) as node:
        web = airport_bridge(node, [])
        mid = node.state.mission_id
        web.register(mid, 'A', 'S1', 'G2')
        web.register(mid, 'B', 'S1', 'G1')
        assert node.state.apply(mock_optimizer(node.request))
    with manager(db) as node:
        web = airport_bridge(node, [])
        for event in ('pick', 'drop'):
            goal = node.claim_next_goal()
            assert node.arrive(goal.step_id)
            if event == 'drop':
                web.register(mid, 'C', 'S2', 'G1')
            assert web.handoff(mid, goal.step_id, event)['outcome'] == 'accepted'
        assert web.handoff(mid, 'A-PICKUP', 'late')['outcome'] == 'rejected'
    with manager(db) as node:
        web = airport_bridge(node, [])
        web.ready = lambda: True
        assert web.run(mid)['outcome'] == 'rejected'
        assert node.request.start_waypoint_id == 'G2'
        assert {s.job_id for s in node.request.pending_steps} == {'B', 'C'}
        assert node.current_goal() is None and not web.authorized


def test_handoff_before_optimizer_reply_waits_for_full_plan(endpoints):
    node, _, executor, optimizer = endpoints
    sends = []
    web = airport_bridge(node, sends)
    mid = node.state.mission_id
    web.register(mid, 'A', 'S1', 'G2')
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    assert web.run(mid)['outcome'] == 'accepted'
    web.advance()
    assert node.arrive('A-PICKUP')
    web.register(mid, 'B', 'S2', 'G1')
    assert web.handoff(mid, 'A-PICKUP', 'loaded')['outcome'] == 'accepted'
    web.advance()
    assert len(sends) == 1 and web.authorized
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    web.advance()
    assert len(sends) == 2 and sends[-1].plan_version == 2
    assert node.state.order == ['B-PICKUP', 'B-DROPOFF']


def ready_bridge():
    from mission_manager.web_gateway import WebMission

    services = {name: True for name in ('optimizer', 'dispatch', 'lookup', 'stop')}
    sends = []

    def service(name):
        return SimpleNamespace(service_is_ready=lambda: services[name])

    state = SimpleNamespace(
        mission_id='m', cost_revision='r', steps={'s': None}, completed=set(), current=None,
        order=['s'], waiting=False, nav_goal_id=None, recovery_required=False)
    manager = SimpleNamespace(
        state=state, mission_status='active', devices_ready=lambda: True, payload_ready=lambda: True,
        optimizer=service('optimizer'), current_goal=lambda: None, claim_next_goal=lambda: 'goal')
    nav = SimpleNamespace(dispatch_client=service('dispatch'), lookup_client=service('lookup'),
                          dispatch=lambda goal: sends.append(goal) or True)
    web = WebMission(manager, nav, 'r', {'HOME'}, stop_available=lambda: services['stop'])
    return web, services, sends


@pytest.mark.parametrize('service', ['optimizer', 'dispatch', 'lookup', 'stop'])
@pytest.mark.parametrize('duplicate_run', [False, True])
def test_service_lost_before_dispatch_needs_fresh_run(service, duplicate_run):
    web, services, sends = ready_bridge()
    assert web.run('m')['outcome'] == 'accepted'
    assert web.run('m')['outcome'] == 'accepted'
    services[service] = False
    if duplicate_run:
        assert web.run('m')['outcome'] == 'rejected'
    else:
        web.advance()
    services[service] = True
    web.advance()
    assert sends == [] and not web.authorized
    assert web.run('m')['outcome'] == 'accepted'
    web.advance()
    assert sends == ['goal']


def test_dispatch_refused_before_send_needs_fresh_run():
    web, _, sends = ready_bridge()
    assert web.run('m')['outcome'] == 'accepted'
    dispatch = web.navigation.dispatch
    web.navigation.dispatch = lambda goal: False
    web.advance()
    web.navigation.dispatch = dispatch
    web.advance()
    assert sends == [] and not web.authorized
    assert web.run('m')['outcome'] == 'accepted'
    web.advance()
    assert sends == ['goal']


def test_replan_commit_failure_retries_from_durable_handoff(endpoints):
    import sqlite3

    node, server, executor, optimizer = endpoints
    sends = []
    web = airport_bridge(node, sends)
    mid = node.state.mission_id
    web.register(mid, 'A', 'S1', 'G2')
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    assert web.run(mid)['outcome'] == 'accepted'
    web.advance()
    web.register(mid, 'B', 'S2', 'G1')
    until(lambda: node.plan_status == 'deferred', executor, optimizer)
    assert node.arrive('A-PICKUP')

    # Fail only the new plan write, after the operator event is committed.
    node.state.db.execute("""
        CREATE TRIGGER fail_plan BEFORE UPDATE ON mission
        WHEN json_extract(NEW.snapshot, '$.active_version') = 2
        BEGIN SELECT RAISE(ABORT, 'plan not saved'); END
    """)
    with pytest.raises(sqlite3.DatabaseError, match='plan not saved'):
        web.handoff(mid, 'A-PICKUP', 'loaded')
    node.state.db.execute('DROP TRIGGER fail_plan')
    assert web.handoff(mid, 'A-PICKUP', 'loaded')['outcome'] == 'accepted'
    assert node.state.completed == {'A-PICKUP'} and node.state.active_version == 1
    web.advance()
    assert len(sends) == 1 and not web.authorized
    assert web.run(mid)['outcome'] == 'rejected'
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    assert server.requests[-1].start_waypoint_id == 'S1'
    assert server.requests[-1].completed_step_ids == ['A-PICKUP']
    assert web.run(mid)['outcome'] == 'accepted'
    web.advance()
    assert len(sends) == 2 and sends[-1].plan_version == 2
    assert sends[-1].step_id == 'A-DROPOFF' and node.state.order == ['B-PICKUP', 'B-DROPOFF']


def test_claim_write_failure_revokes_run_until_operator_retries(endpoints):
    node, _, executor, optimizer = endpoints
    sends = []
    web = airport_bridge(node, sends)
    mid = node.state.mission_id
    web.register(mid, 'A', 'S1', 'G2')
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    assert web.run(mid)['outcome'] == 'accepted'
    node.state.db.execute('PRAGMA query_only=ON')
    web.advance()
    assert not web.authorized and not sends and node.current_goal() is None

    node.state.db.execute('PRAGMA query_only=OFF')
    web.advance()
    assert not sends
    assert web.run(mid)['outcome'] == 'accepted'
    web.advance()
    assert len(sends) == 1 and sends[0].step_id == 'A-PICKUP'


def test_uuid_write_failure_never_sends_before_new_run(endpoints, monkeypatch):
    from mission_manager.navigation_services import NavigationServices
    from mission_manager.web_gateway import WebMission

    node, _, executor, optimizer = endpoints
    nav = NavigationServices(node)
    sent = []
    for client in (nav.dispatch_client, nav.lookup_client):
        monkeypatch.setattr(client, 'service_is_ready', lambda: True)
    monkeypatch.setattr(nav.dispatch_client, 'call_async', lambda req: sent.append(req.nav_goal_id))
    web = WebMission(node, nav, 'r1', {'HOME', 'S1', 'G2'})
    mid = node.state.mission_id
    web.register(mid, 'A', 'S1', 'G2')
    until(lambda: node.plan_status == 'applied', executor, optimizer)
    assert web.run(mid)['outcome'] == 'accepted'
    node.state.db.execute("""
        CREATE TRIGGER fail_bind BEFORE UPDATE ON mission
        WHEN json_extract(NEW.snapshot, '$.nav_goal_id') IS NOT NULL
        BEGIN SELECT RAISE(ABORT, 'UUID not saved'); END
    """)
    web.advance()
    assert not web.authorized and not sent
    assert node.state.current == 'A-PICKUP' and node.state.nav_goal_id is None
    node.state.db.execute('DROP TRIGGER fail_bind')
    web.advance()
    assert not sent
    assert web.run(mid)['outcome'] == 'accepted'
    web.advance()
    web.advance()
    assert node.state.nav_goal_id and sent == [node.state.nav_goal_id]


@pytest.mark.parametrize('already_moving', [False, True])
def test_registration_retries_after_request_write_failure(endpoints, already_moving):
    import sqlite3

    node, server, executor, optimizer = endpoints
    sends = []
    web = airport_bridge(node, sends)
    mid = node.state.mission_id
    if already_moving:
        web.register(mid, 'A', 'S1', 'G2')
        until(lambda: node.plan_status == 'applied', executor, optimizer)
        assert web.run(mid)['outcome'] == 'accepted'
        web.advance()
        web.register(mid, 'B', 'S2', 'G1')
        until(lambda: node.plan_status == 'deferred', executor, optimizer)

    goal = node.current_goal()
    issued = node.state.latest_request_id
    node.state.db.execute("""
        CREATE TRIGGER fail_request BEFORE UPDATE ON mission
        WHEN json_extract(NEW.snapshot, '$.latest_request_id') >
             json_extract(OLD.snapshot, '$.latest_request_id')
        BEGIN SELECT RAISE(ABORT, 'request not saved'); END
    """)
    with pytest.raises(sqlite3.DatabaseError, match='request not saved'):
        web.register(mid, 'C', 'S1', 'G1')
    node.state.db.execute('DROP TRIGGER fail_request')

    # Retrying the same unconfirmed order must actually schedule a full route.
    assert web.register(mid, 'C', 'S1', 'G1')['outcome'] == 'accepted'
    assert node.request is not None and node.request.request_id == issued + 1
    assert node.current_goal() == goal
    assert web.register(mid, 'C', 'S1', 'G1')['outcome'] == 'accepted'
    until(lambda: node.plan_status == ('deferred' if goal else 'applied'), executor, optimizer)
    assert len(server.requests) == issued + 1
    if goal:
        assert node.arrive(goal.step_id)
        assert web.handoff(mid, goal.step_id, 'loaded')['outcome'] == 'accepted'
        assert sends == [goal]
    assert set(node.state.order) == web._pending()
    assert node.state.order[-2:] == ['C-PICKUP', 'C-DROPOFF']


@pytest.mark.parametrize('endpoints', [(2, True)], indirect=True)
def test_auto_dispatch_requires_new_order_plan_and_two_beams(endpoints):
    from mission_manager.web_gateway import InputConflict, RecoveryPending, WebMission
    manager, _, executor, optimizer = endpoints
    sends = []
    service = SimpleNamespace(service_is_ready=lambda: True)
    nav = SimpleNamespace(dispatch_client=service, lookup_client=service,
                          dispatch=lambda goal: sends.append(goal) or True)
    web = WebMission(manager, nav, 'r1', {'HOME', 'S1', 'G1', 'S2', 'G2'}, auto_dispatch=True)
    mid = manager.state.mission_id
    web.register(mid, 'A', 'S1', 'G1')
    web.advance()
    assert not sends
    until(lambda: manager.plan_status == 'applied', executor, optimizer)
    web.advance()
    assert not sends
    manager.observe_slots(False, False)
    web.advance()
    assert [g.waypoint_id for g in sends] == ['S1']
    web.register(mid, 'B', 'S2', 'G2')
    until(lambda: manager.candidate is not None, executor, optimizer)
    assert manager.arrive('A-PICKUP')
    hold = web.hold(mid)
    manager.observe_slots(True, False)
    assert web.snapshot()['control_hold']['confirmed']
    with pytest.raises(RecoveryPending):
        web.run(mid)
    with pytest.raises(RecoveryPending):
        web.handoff(mid, 'A-PICKUP', 'blocked')
    with pytest.raises(InputConflict):
        web.release(mid, 'stale')
    assert web.release(mid, hold['hold_id'])['outcome'] == 'accepted'
    assert web.handoff(mid, 'A-PICKUP', 'loaded')['outcome'] == 'accepted'
    web.advance()
    assert len(sends) == 2
    assert manager.state.slot_jobs == ['A', None]


@pytest.mark.parametrize('endpoints', [(2, True)], indirect=True)
def test_release_hold_after_home_arrival_does_not_dispatch_again(endpoints):
    from mission_manager.navigation_services import NavigationServices
    from mission_manager.web_gateway import InputConflict, WebMission

    manager, _, executor, optimizer = endpoints
    stops, sends = [], []
    nav = NavigationServices(manager, request_stop=stops.append)
    service = SimpleNamespace(service_is_ready=lambda: True)
    nav.dispatch_client = nav.lookup_client = service
    nav.dispatch = lambda goal, prepared: nav.boundary.submit_once(prepared, sends.append)
    web = WebMission(manager, nav, 'r1', {'HOME', 'S1', 'G1'}, auto_dispatch=True)
    mid = manager.state.mission_id
    web.register(mid, 'A', 'S1', 'G1')
    until(lambda: manager.plan_status == 'applied', executor, optimizer)
    manager.observe_slots(False, False)
    for step, loaded in [('A-PICKUP', True), ('A-DROPOFF', False)]:
        web.advance()
        assert manager.arrive(step)
        manager.observe_slots(loaded, False)
        assert web.handoff(mid, step, 'evt-' + step)['outcome'] == 'accepted'

    web.advance()
    assert manager.mission_status == 'returning_home'
    hold = web.hold(mid)
    lookup = nav.boundary.begin_recovery_lookup()
    nav._record_lookup(lookup, NavigationObservation.ARRIVED)
    assert manager.mission_status == 'completed'
    assert web.snapshot()['control_hold']['can_release']
    with pytest.raises(InputConflict):
        web.release(mid, 'stale')
    assert web.release(mid, hold['hold_id'])['outcome'] == 'accepted'
    web.advance()
    assert not web.authorized and web.snapshot()['control_hold'] is None
    assert len(sends) == 3 and manager.mission_status == 'completed'


@pytest.mark.parametrize('endpoints', [(2, True)], indirect=True)
def test_operator_hold_does_not_claim_restart_with_no_saved_goal(endpoints):
    from mission_manager.navigation_services import NavigationServices
    from mission_manager.web_gateway import WebMission

    manager, _, executor, optimizer = endpoints
    service = SimpleNamespace(service_is_ready=lambda: True)
    nav = NavigationServices(manager, request_stop=lambda *_: None)
    nav.dispatch_client = nav.lookup_client = service
    web = WebMission(manager, nav, 'r1', {'HOME', 'S1', 'G1'}, auto_dispatch=True)
    mid = manager.state.mission_id
    web.register(mid, 'A', 'S1', 'G1')
    until(lambda: manager.plan_status == 'applied', executor, optimizer)
    manager.observe_slots(False, False)
    # Recovery between committing the step and saving the navigation UUID.
    assert manager.claim_next_goal()
    assert not manager.state.nav_goal_id
    manager.state.recovery_required = True
    hold = web.hold(mid)
    assert web.snapshot()['control_hold']['separate_recovery']
    assert web.release(mid, hold['hold_id'])['outcome'] == 'accepted'
    assert web.snapshot()['control_hold'] is None
    assert manager.state.recovery_required and not web.authorized

"""Exercise A readiness without a robot or navigation server."""
from contextlib import contextmanager
from types import SimpleNamespace

import pytest
from rclpy.context import Context
from rclpy.parameter import Parameter

from mission_manager.node import MissionManager, NavigationObservation
from mission_manager.navigation_services import NavigationServices
from mission_manager.navigation_boundary import RecoveryReport
from mission_manager.web_gateway import WebMission
from test_contract import mock_optimizer
from test_dds import job


@contextmanager
def one_bag(path, **kwargs):
    with Context() as ctx:
        node = MissionManager(context=ctx, parameter_overrides=[
            Parameter('database_path', value=str(path)),
            Parameter('max_payload_bags', value=1),
            Parameter('monitor_bag_slots', value=True)], **kwargs)
        try:
            if not node.state.steps:
                node.state.add_steps(job('a') + job('b'))
                plan = mock_optimizer(node.state.request('HOME', 'r'))
                plan.ordered_step_ids = ['a-p', 'a-d', 'b-p', 'b-d']
                assert node.state.apply(plan)
            yield node
        finally:
            node.destroy_node()


def test_one_bag_two_beams(tmp_path):
    with one_bag(tmp_path / 'db') as node:
        node.observe_slots(False, False)
        assert not node._fits_capacity(['a-p', 'b-p', 'a-d', 'b-d'])
        for step in ('a-p', 'a-d', 'b-p', 'b-d'):
            assert node.claim_next_goal().step_id == step
            assert node.arrive(step)
            node.observe_slots(step.endswith('p'), True)
            assert not node.slot_status()['handoff_ready']
            node.observe_slots(step.endswith('p'), False)
            assert node.handoff(step, node.state.mission_id, step) == 'accepted'
            assert node.state.slot_jobs[1] is None
        assert node.mission_status == 'completed'


def test_real_gate_and_stop(tmp_path, monkeypatch):
    from mission_manager.readiness import Readiness
    now = [10.]
    gate = Readiness(clock=lambda: now[0])
    with one_bag(tmp_path / 'db', readiness=gate) as node:
        node.observe_slots(False, False)
        stops = []
        with pytest.raises(ValueError, match='stop'):
            NavigationServices(node)
        bridge = NavigationServices(node, request_stop=stops.append)
        for client in (node.optimizer, bridge.dispatch_client, bridge.lookup_client):
            monkeypatch.setattr(client, 'service_is_ready', lambda: True)
        web = WebMission(node, bridge, 'r', {'HOME', 'A'})
        mid = node.state.mission_id
        for hw, nav in [(None, None), (True, None), (False, True), (True, False), (1, True)]:
            gate.observe(hw, nav, now[0])
            assert not web.ready() and web.run(mid)['outcome'] == 'rejected'
            assert node.claim_next_goal() is None
        gate.observe(True, True, now[0])
        assert web.run(mid)['outcome'] == 'accepted'
        now[0] += 2
        web.advance()
        assert not web.authorized and node.current_goal() is None
        gate.observe(True, True, now[0])
        web.advance()
        assert node.current_goal() is None
        goal = node.claim_next_goal()
        ticket = bridge.boundary.prepare_dispatch(goal)
        gate.observe(False, True, now[0])
        assert not bridge.boundary.submit_once(ticket, lambda _: pytest.fail('sent'))
        gate.observe(True, True, now[0])
        assert bridge.boundary.submit_once(ticket, lambda _: None)
        now[0] += 2
        bridge._poll()
        gate.observe(True, True, now[0])
        bridge._poll()
        assert stops == [ticket.nav_goal_id] * 2
        assert node.state.recovery_required
        assert not bridge.boundary.observe(ticket, NavigationObservation.ARRIVED)
        lookup = bridge.boundary.begin_recovery_lookup()
        assert bridge.boundary.handle_recovery_report(RecoveryReport(
            lookup, NavigationObservation.NO_ACTIVE_GOAL, True))
        gate.observe(True, False, now[0])
        assert bridge.approve_retry(lookup, explicitly_approved=True) is None
        gate.observe(True, True, now[0])
        assert bridge.approve_retry(lookup) is None
        assert bridge.approve_retry(lookup, explicitly_approved=True).attempt_id != goal.attempt_id


@pytest.mark.parametrize('poll_while_stale', [False, True])
@pytest.mark.parametrize('lost_ack', [False, True])
def test_gate_expiry_during_uuid_commit_needs_fresh_run(
        tmp_path, monkeypatch, poll_while_stale, lost_ack):
    from mission_manager.persistence import RecoveryPending
    from mission_manager.readiness import Readiness

    now = [0.0]
    gate = Readiness(clock=lambda: now[0])
    gate.observe(True, True, now[0])
    path = tmp_path / 'mission.sqlite'
    sent, stops = [], []
    with one_bag(path, readiness=gate) as node:
        node.observe_slots(False, False)
        nav = NavigationServices(node, request_stop=stops.append)
        for client in (node.optimizer, nav.dispatch_client, nav.lookup_client):
            monkeypatch.setattr(client, 'service_is_ready', lambda: True)

        def send(request):
            sent.append(request.nav_goal_id)
            if lost_ack:
                raise RuntimeError('transport failed after sending')
            return SimpleNamespace(done=lambda: False)

        monkeypatch.setattr(nav.dispatch_client, 'call_async', send)
        web = WebMission(node, nav, 'r', {'HOME', 'A'})
        mid = node.state.mission_id
        assert web.run(mid)['outcome'] == 'accepted'
        commit = node.state._commit

        def slow_commit(candidate):
            commit(candidate)
            if candidate.nav_goal_id:
                now[0] += 0.002

        monkeypatch.setattr(node.state, '_commit', slow_commit)
        now[0] = 0.999
        web.advance()
        gid = node.state.nav_goal_id
        assert gid and not web.authorized and not sent
        if poll_while_stale:
            nav._poll()
        gate.observe(True, True, now[0])
        nav._poll()
        web.advance()
        assert not node.state.recovery_required and not stops and not sent
        assert not nav.dispatch(node.current_goal())  # plain dispatch cannot release the UUID
        assert web.run(mid)['outcome'] == 'accepted'
        web.advance()
        assert sent == [gid] and nav.boundary.prepared_ticket() is None
        if lost_ack:
            assert node.state.recovery_required
            with pytest.raises(RecoveryPending):
                web.run(mid)
            monkeypatch.setattr(nav.lookup_client, 'service_is_ready', lambda: False)
        else:
            assert web.run(mid)['outcome'] == 'accepted'
        for _ in range(3):
            web.advance()
            nav._poll()
        assert sent == [gid]


def test_reopen_cannot_recreate_prepared_ticket(tmp_path, monkeypatch):
    from mission_manager.persistence import RecoveryPending

    path = tmp_path / 'mission.sqlite'
    with one_bag(path) as node:
        node.observe_slots(False, False)
        nav = NavigationServices(node)
        ticket = nav.boundary.prepare_dispatch(node.claim_next_goal())
        assert ticket is not None
    with one_bag(path) as node:
        node.observe_slots(False, False)
        nav = NavigationServices(node)
        monkeypatch.setattr(nav.dispatch_client, 'service_is_ready', lambda: True)
        monkeypatch.setattr(nav.dispatch_client, 'call_async', lambda _: pytest.fail('sent'))
        web = WebMission(node, nav, 'r', {'HOME', 'A'})
        assert node.state.nav_goal_id == ticket.nav_goal_id
        assert nav.boundary.prepared_ticket() is None
        with pytest.raises(RecoveryPending):
            web.run(node.state.mission_id)
        assert not nav.dispatch(ticket.goal, prepared=ticket)


def test_out_of_order_readiness_is_not_a_fresh_pass():
    from mission_manager.readiness import Readiness
    gate = Readiness(clock=lambda: 20.)
    gate.observe(False, True, 19.8)
    gate.observe(True, True, 19.7)
    assert not gate.ready()
    for stamp in (0., 21., float('nan')):
        gate.observe(True, True, stamp)
        assert not gate.ready()


def test_stationary_scan_uses_angles_not_fixed_sample_count():
    from mission_manager.preflight import scan_bins, lost_sectors
    from math import pi
    def scan(n, blocked):
        return SimpleNamespace(angle_min=-pi, angle_max=pi, angle_increment=2*pi/n, range_min=.16,
                               range_max=8., ranges=[float('inf') if blocked and
                               abs(i*360/n-180) < 4 else 2. for i in range(n)])
    before = [scan_bins(scan(n, False)) for n in (233, 234)*4]
    after = [scan_bins(scan(n, True)) for n in (234, 233)*4]
    assert lost_sectors(before, before) == []
    assert 0 in lost_sectors(before, after)
    assert 90 not in lost_sectors(before, after)


def test_invalid_scan_does_not_pass():
    from mission_manager.preflight import scan_bins
    frame = SimpleNamespace(angle_min=0., angle_max=6.26, angle_increment=.02,
                            range_min=.16, range_max=8., ranges=[float('nan')]*314)
    assert not scan_bins(frame)
    frame.ranges = [0., .1, 9., 1., float('inf')]
    frame.angle_max = .08
    assert list(scan_bins(frame).values()) == [1.]


def test_zero_minimum_does_not_validate_zero_or_obscure_a_neighbor():
    from mission_manager.preflight import scan_bins
    frame = SimpleNamespace(angle_min=0., angle_max=.01, angle_increment=.01,
                            range_min=0., range_max=8., ranges=[0., 0.])
    assert scan_bins(frame) == {}
    frame.ranges[1] = .16
    assert scan_bins(frame) == {0: .16}


@pytest.mark.parametrize('n,last', [(1, 0.), (240, 0.), (240, 361.), (241, 360.),
                                    (240, float('nan')), (240, float('inf'))])
def test_bad_scan_geometry_cannot_vote_for_coverage(n, last):
    from collections import Counter
    from math import radians
    from mission_manager.preflight import scan_bins
    frame = SimpleNamespace(angle_min=0., angle_max=radians(last), angle_increment=radians(1.5),
                            range_min=0., range_max=8., ranges=[2.] * n)
    sampled = Counter()
    assert not scan_bins(frame, sampled=sampled)
    assert not sampled


@pytest.mark.parametrize('last', [358.5, 359.25, 360.])
def test_stock_scan_accepts_float32_end_and_partial_final_interval(last):
    from array import array
    from math import radians
    from mission_manager.preflight import scan_bins
    start, end, step = array('f', map(radians, [-180., last - 180., 1.5]))
    frame = SimpleNamespace(angle_min=start, angle_max=end, angle_increment=step,
                            range_min=0., range_max=8., ranges=[2.] * 240)
    assert len(scan_bins(frame)) == 180


def test_last_measured_bearing_not_an_extra_beam_limits_the_scan():
    from math import radians
    from mission_manager.preflight import scan_bins
    frame = SimpleNamespace(angle_min=0., angle_max=radians(359.1),
                            angle_increment=radians(359./238), range_min=0.,
                            range_max=8., ranges=[2.] * 238 + [.185])
    assert .185 in scan_bins(frame).values()
    frame.angle_max = radians(360.2)
    assert not scan_bins(frame)


def test_300mm_is_near_and_unobserved_directions_are_inconclusive():
    from array import array
    from mission_manager.preflight import lost_sectors
    near, far = array('f', [.30, .301])
    before = [{0: near, 2: far, 4: far, 6: far}] * 5
    after = [{0: .20, 2: near}] * 5
    assert lost_sectors(before, after, sampled={0: 5, 2: 5, 4: 5}) == [2, 4]


def test_preflight_rejects_broken_stream_even_with_a_fresh_last_stamp():
    from mission_manager.preflight import live_stream
    assert not live_stream([1, 2, 3, 4, 1_000_000_004], 1_000_000_005)


def test_preflight_no_robot(tmp_path):
    from mission_manager.preflight import capture
    with Context() as ctx:
        from rclpy.node import Node
        node = Node('empty_preflight', context=ctx, namespace='/absent_preflight')
        try:
            result = capture(node, .15)
            assert not result['signals_present']
            assert result['scan_frames'] == result['odom_frames'] == 0
            assert result['slots'] == [None, None]
            assert not node.count_publishers('/absent_preflight/cmd_vel')
        finally:
            node.destroy_node()


def test_frozen_stamp_or_stale_sensor_cannot_pass():
    from mission_manager.preflight import live_stream
    now = 10_000_000_000
    fresh = [now - i * 100_000_000 for i in reversed(range(5))]
    assert live_stream(fresh, now)
    assert not live_stream([now] * 6, now)
    assert not live_stream(fresh, now + 2_000_000_000)
    assert not live_stream(fresh, now - 2_000_000_000)


def test_bag_resume_http_requires_current_stop_and_explicit_approval(tmp_path, monkeypatch):
    import asyncio
    from aiohttp.test_utils import TestClient, TestServer
    from mission_manager.web_gateway import make_app
    from mission_manager import navigation_services

    with one_bag(tmp_path / 'db') as node:
        stopped, sent = [], []
        nav = NavigationServices(node, request_stop=stopped.append)
        for client in (node.optimizer, nav.dispatch_client, nav.lookup_client):
            monkeypatch.setattr(client, 'service_is_ready', lambda: True)
        from rclpy.task import Future
        monkeypatch.setattr(nav.dispatch_client, 'call_async',
                            lambda req: sent.append(req.nav_goal_id) or Future())
        web = WebMission(node, nav, 'r', {'HOME', 'A'})
        node.observe_slots(False, False)
        assert node.arrive(node.claim_next_goal().step_id)
        node.observe_slots(True, False)
        mid = node.state.mission_id
        assert node.handoff('load', mid, 'a-p') == 'accepted'
        goal = node.claim_next_goal()
        assert nav.dispatch(goal)
        body = dict(mission_id=mid, attempt_id=goal.attempt_id)

        def report(observation):
            lookup = nav.boundary.begin_recovery_lookup()
            nav._record_lookup(lookup, observation, True)

        async def scenario():
            async with TestClient(TestServer(make_app(web))) as c:
                async def state():
                    return (await (await c.get('/v1/state')).json())['bag_resume']

                async def approve(status, **overrides):
                    res = await c.post('/v1/resume', json={**body, **overrides})
                    assert res.status == status, await res.text()
                    return await res.json()

                assert await state() is None
                await approve(409)
                node.observe_slots(None, False)
                nav._poll()
                assert stopped == sent and node.state.recovery_required
                assert await state() is None
                node.observe_slots(False, False)
                nav._poll()
                assert await state() == {'slots': [1], 'ready': False}
                report(NavigationObservation.NO_ACTIVE_GOAL)
                await approve(409)
                node.observe_slots(False, True)
                await approve(409)
                node.observe_slots(True, False)
                report(NavigationObservation.UNKNOWN)
                await approve(409)
                report(NavigationObservation.NO_ACTIVE_GOAL)
                assert (await state())['ready']
                assert len(sent) == 1
                await approve(409, attempt_id='stale')
                await approve(409, mission_id='stale')
                await approve(422, force='yes')
                node.observe_slots(None, False)
                await approve(409)
                node.observe_slots(True, False)
                now = [navigation_services.monotonic() + 3.]
                monkeypatch.setattr(navigation_services, 'monotonic', lambda: now[0])
                await approve(409)
                monkeypatch.setattr(nav.lookup_client, 'call_async', lambda req: Future())
                lookup = nav.lookup()
                now[0] += 2.1
                nav._record_lookup(lookup, NavigationObservation.NO_ACTIVE_GOAL, True)
                await approve(409)
                report(NavigationObservation.NO_ACTIVE_GOAL)
                node.state.db.execute('PRAGMA query_only=ON')
                await approve(503)
                assert node.current_goal() == goal and len(sent) == 1
                node.state.db.execute('PRAGMA query_only=OFF')
                assert (await approve(200))['outcome'] == 'accepted'
                await approve(409)
                web.advance()
                web.advance()
                assert await state() is None
                assert len(set(sent)) == len(sent) == 2
                assert node.current_goal().attempt_id != goal.attempt_id
                assert node.state.slot_jobs == ['a', None] and node.state.completed == {'a-p'}

        asyncio.run(scenario())


@pytest.mark.parametrize('invalid_time', [9.9, 11., float('nan')])
def test_readiness_does_not_revive_without_a_new_observation(invalid_time):
    from mission_manager.readiness import Readiness
    now = [10.]
    gate = Readiness(clock=lambda: now[0])
    gate.observe(True, True, now[0])
    assert gate.ready()
    now[0] = invalid_time
    assert not gate.ready()
    now[0] = 10.5
    assert not gate.ready()
    gate.observe(True, True, now[0])
    assert gate.ready()


@pytest.mark.parametrize('phase', ['claim', 'uuid'])
@pytest.mark.parametrize('service', ['optimizer', 'dispatch', 'lookup', 'stop'])
def test_service_lost_during_dispatch_commit_needs_fresh_run(
        tmp_path, monkeypatch, phase, service):
    from logistics_msgs.srv import DispatchGoal, ReportGoalEvent
    from rclpy.task import Future

    sent, stops = [], []
    available = dict.fromkeys(('optimizer', 'dispatch', 'lookup', 'stop'), True)
    with one_bag(tmp_path / 'mission.sqlite') as node:
        node.observe_slots(False, False)
        nav = NavigationServices(node, request_stop=stops.append)
        web = WebMission(node, nav, 'r', {'HOME', 'A'}, stop_available=lambda: available['stop'])
        for name, client in [('optimizer', node.optimizer), ('dispatch', nav.dispatch_client),
                             ('lookup', nav.lookup_client)]:
            monkeypatch.setattr(client, 'service_is_ready', lambda name=name: available[name])

        def send(request):
            sent.append(request)
            receipt = Future()
            receipt.set_result(DispatchGoal.Response(
                attempt_id=request.attempt_id, nav_goal_id=request.nav_goal_id,
                result=DispatchGoal.Response.RESULT_ACCEPTED, goal_state=DispatchGoal.Response.STATE_SENT))
            return receipt

        monkeypatch.setattr(nav.dispatch_client, 'call_async', send)
        mid = node.state.mission_id
        assert web.run(mid)['outcome'] == 'accepted'
        commit = node.state._commit

        def lose_service(candidate):
            commit(candidate)
            if bool(candidate.nav_goal_id) == (phase == 'uuid'):
                available[service] = False

        with monkeypatch.context() as fault:
            fault.setattr(node.state, '_commit', lose_service)
            web.advance()
        assert not web.ready() and not sent and not web.authorized
        goal, gid = node.current_goal(), node.state.nav_goal_id
        assert goal and (gid is not None) == (phase == 'uuid')
        available[service] = True
        nav._poll()
        web.advance()
        assert not sent and not stops and not node.state.recovery_required

        assert web.run(mid)['outcome'] == 'accepted'
        web.advance()
        web.advance()
        request, = sent
        assert node.current_goal() == goal
        assert request.nav_goal_id == node.state.nav_goal_id and (not gid or request.nav_goal_id == gid)
        context = {k: getattr(request, k) for k in request.get_fields_and_field_types()}
        event = ReportGoalEvent.Request
        for seq, kind in enumerate((event.EVENT_ACCEPTED, event.EVENT_SUCCEEDED), 1):
            msg = event(**context, event=kind, event_seq=seq)
            assert nav._report_event(msg, ReportGoalEvent.Response()).handled
        node.observe_slots(True, False)
        assert web.handoff(mid, goal.step_id, 'load')['outcome'] == 'accepted'

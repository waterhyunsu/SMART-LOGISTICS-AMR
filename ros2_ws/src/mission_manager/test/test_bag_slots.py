"""A-side two-slot interlock with simulated, debounced beam readings."""
from contextlib import contextmanager
import sqlite3

import pytest
from rclpy.context import Context
from rclpy.parameter import Parameter

from mission_manager.navigation_boundary import NavigationDispatchBoundary
from mission_manager.node import MissionManager, NavigationObservation
from mission_manager.persistence import PersistentMission
from test_contract import mock_optimizer
from test_dds import job


@contextmanager
def monitored(path):
    context = Context()
    context.init(args=[])
    node = MissionManager(context=context, parameter_overrides=[
        Parameter('database_path', value=str(path)),
        Parameter('max_payload_bags', value=2),
        Parameter('monitor_bag_slots', value=True)])
    try:
        state = node.state
        if not state.steps:
            state.add_steps(job('a') + job('b'))
            plan = mock_optimizer(state.request('HOME', 'r'))
            plan.ordered_step_ids = ['a-p', 'b-p', 'a-d', 'b-d']
            assert state.apply(plan)
        yield node
    finally:
        node.destroy_node()
        context.shutdown()


def test_two_slots_require_correct_beam_and_operator(tmp_path):
    with monitored(tmp_path / 'db') as node:
        state = node.state
        assert node.claim_next_goal() is None
        node.observe_slots(False, False)
        for step, target, readings, jobs in [
                ('a-p', 1, (True, False), ['a', None]),
                ('b-p', 2, (True, True), ['a', 'b']),
                ('a-d', 1, (False, True), [None, 'b']),
                ('b-d', 2, (False, False), [None, None])]:
            assert node.claim_next_goal().step_id == step
            assert node.arrive(step)
            assert node.slot_status()['target_slot'] == target
            assert node.handoff('early'+step, state.mission_id, step) == 'rejected'
            node.observe_slots(*reversed(readings))
            if readings[0] != readings[1]:
                assert node.handoff('wrong'+step, state.mission_id, step) == 'rejected'
            node.observe_slots(*readings)
            assert state.waiting and node.claim_next_goal() is None
            assert node.handoff(step, state.mission_id, step) == 'accepted'
            assert state.slot_jobs == jobs
            assert node.handoff(step, state.mission_id, step) == 'accepted'
            assert node.handoff('early'+step, state.mission_id, step) == 'rejected'
        assert node.mission_status == 'completed'


def test_loss_before_send_and_while_moving(tmp_path, monkeypatch):
    with monitored(tmp_path / 'db') as node:
        node.observe_slots(False, False)
        goal = node.claim_next_goal()
        boundary = NavigationDispatchBoundary(node)
        node.observe_slots(None, False)
        assert boundary.prepare_dispatch(goal) is None
        node.observe_slots(False, False)
        ticket = boundary.prepare_dispatch(goal)
        node.observe_slots(True, False)
        assert not boundary.submit_once(ticket, lambda _: pytest.fail('unexpected send'))
        node.observe_slots(False, False)
        sent = []
        assert boundary.submit_once(ticket, sent.append)
        assert sent == [ticket]
        node.observe_slots(True, False)
        assert boundary.observe(ticket, NavigationObservation.ARRIVED)
        assert node.handoff('bad', node.state.mission_id, 'a-p') == 'rejected'
        node.observe_slots(False, False)
        node.observe_slots(True, False)
        assert node.handoff('ok', node.state.mission_id, 'a-p') == 'accepted'
        assert node.claim_next_goal().step_id == 'b-p'
        node.observe_slots(False, False)
        assert node.slot_status()['alarm']
        node.arrive('b-p')
        node.observe_slots(True, True)
        assert node.handoff('lost', node.state.mission_id, 'b-p') == 'rejected'
        node.observe_slots(True, False)
        node.observe_slots(True, True)
        monkeypatch.setattr('mission_manager.node.monotonic', lambda: float('inf'))
        assert node.handoff('stale', node.state.mission_id, 'b-p') == 'rejected'


def test_slot_commit_and_restart(tmp_path):
    path = tmp_path / 'db'
    with monitored(path) as node:
        node.observe_slots(False, False)
        node.claim_next_goal()
        node.arrive('a-p')
        node.observe_slots(True, False)
        state = node.state
        state.db.execute('PRAGMA query_only=ON')
        with pytest.raises(sqlite3.OperationalError):
            node.handoff('event', state.mission_id, 'a-p')
        assert state.slot_jobs == [None, None] and not state.handoff_results
        state.db.execute('PRAGMA query_only=OFF')
        assert node.handoff('event', state.mission_id, 'a-p') == 'accepted'
    with pytest.raises(ValueError):
        PersistentMission(path, 'other')
    with monitored(path) as node:
        assert node.state.slot_jobs == ['a', None]
        assert node.handoff('event', node.state.mission_id, 'a-p') == 'accepted'
        assert node.claim_next_goal() is None
        node.observe_slots(True, False)
        assert node.claim_next_goal().step_id == 'b-p'


def test_web_slot_state_and_unconfirmed_handoff(tmp_path):
    import asyncio
    from types import SimpleNamespace
    from aiohttp.test_utils import TestClient, TestServer
    from mission_manager.web_gateway import WebMission, make_app

    with monitored(tmp_path / 'db') as node:
        sends = []
        ready = SimpleNamespace(service_is_ready=lambda: True)
        nav = SimpleNamespace(dispatch_client=ready, lookup_client=ready, dispatch=sends.append)
        web = WebMission(node, nav, 'r', {'A', 'HOME'})
        node.optimizer.service_is_ready = lambda: True
        mission = {'mission_id': node.state.mission_id}

        async def scenario():
            async with TestClient(TestServer(make_app(web))) as client:
                async def slots():
                    return (await (await client.get('/v1/state')).json())['bag_slots']

                assert (await slots())['occupied'] == [None, None]
                assert web.run(**mission)['outcome'] == 'rejected'
                node.observe_slots(False, False)
                assert web.run(**mission)['outcome'] == 'accepted'
                web.advance()
                node.arrive(sends[0].step_id)
                assert not (await slots())['handoff_ready']
                node.observe_slots(True, False)
                status = await slots()
                assert status['handoff_ready'] and status['jobs'] == [None, None]
                assert status['target_slot'] == 1
                event = dict(mission, event_id='ack', step_id='a-p')
                for _ in range(2):
                    res = await client.post('/v1/handoffs', json=event)
                    assert await res.json() == {'outcome': 'accepted'}
                assert (await slots())['jobs'] == ['a', None]
                node.observe_slots(False, None)
                web.advance()
                assert (await slots())['alarm'] and len(sends) == 1

        asyncio.run(scenario())


def test_wrong_slot_during_unloading(tmp_path):
    with monitored(tmp_path / 'db') as node:
        node.observe_slots(False, False)
        for step, sample in [('a-p', (True, False)), ('b-p', (True, True))]:
            node.claim_next_goal()
            node.arrive(step)
            node.observe_slots(*sample)
            assert node.handoff(step, node.state.mission_id, step) == 'accepted'
        node.claim_next_goal()
        node.arrive('a-d')
        node.observe_slots(True, False)
        assert node.slot_status()['alarm']
        assert node.handoff('wrong', node.state.mission_id, 'a-d') == 'rejected'
        assert node.state.slot_jobs == ['a', 'b']


def test_recovery_requires_fresh_observation_after_arrival(tmp_path):
    path = tmp_path / 'db'
    with monitored(path) as node:
        node.observe_slots(False, False)
        node.claim_next_goal()
        node.arrive('a-p')
    with monitored(path) as node:
        node.observe_slots(True, False)
        assert node.state.recovery_required and not node.slot_status()['handoff_ready']
        node.state.reconcile('a-p', arrived=True)
        assert not node.slot_status()['handoff_ready']
        node.observe_slots(True, False)
        assert node.slot_status()['handoff_ready']


@pytest.mark.parametrize('alarm', [False, True])
def test_restored_unload_wait_is_not_a_new_arrival(tmp_path, monkeypatch, alarm):
    now = 10.
    monkeypatch.setattr('mission_manager.node.monotonic', lambda: now)
    path = tmp_path / 'db'
    with monitored(path) as node:
        node.observe_slots(False, False)
        for step, sample in [('a-p', (True, False)), ('b-p', (True, True))]:
            node.claim_next_goal()
            node.arrive(step)
            node.observe_slots(*sample)
            assert node.handoff(step, node.state.mission_id, step) == 'accepted'
        assert node.claim_next_goal().step_id == 'a-d'
        if alarm:
            node.observe_slots(False, True)
        assert node.arrive('a-d')
    with monitored(path) as node:
        now = 11.
        assert node.state.waiting and node.state.recovery_required
        check = node.begin_recovery_check()
        assert node.handle_recovery_observation(check, NavigationObservation.ARRIVED)
        now = 11.1
        # Unloaded at 10.9, after arrival and before the recovery check.
        node.observe_slots(False, True, age=.2)
        assert not node.slot_status()['handoff_ready']
        assert node.state.slot_alarm is alarm
        node.observe_slots(True, True, age=.15)
        assert node.state.slot_alarm is alarm
        node.observe_slots(False, True)
        status = node.slot_status()
        assert status['handoff_ready'] is (not alarm)
        expected = 'rejected' if alarm else 'accepted'
        assert node.handoff('fresh', node.state.mission_id, 'a-d') == expected


def test_corrupt_slot_map_rejected(tmp_path):
    import json
    path = tmp_path / 'db'
    with monitored(path) as node:
        db = node.state.db
        snapshot = json.loads(db.execute('SELECT snapshot FROM mission').fetchone()[0])
        snapshot['slot_jobs'] = ['a', None]
        with db:
            db.execute('UPDATE mission SET snapshot=?', (json.dumps(snapshot),))
    with pytest.raises(ValueError, match='invalid mission snapshot'):
        PersistentMission(path, 'm', monitor_bag_slots=True)


@pytest.mark.parametrize('timing', ['on_time', 'late', 'late_write_error'])
def test_loss_during_travel_survives_restart_at_delivery(tmp_path, monkeypatch, timing):
    now = 10.
    monkeypatch.setattr('mission_manager.node.monotonic', lambda: now)
    path = tmp_path / 'db'
    with monitored(path) as node:
        node.observe_slots(False, False)
        for step, sample in [('a-p', (True, False)), ('b-p', (True, True))]:
            node.claim_next_goal()
            node.arrive(step)
            node.observe_slots(*sample)
            assert node.handoff(step, node.state.mission_id, step) == 'accepted'
        assert node.claim_next_goal().step_id == 'a-d'
        now = 10.4
        if timing == 'on_time':
            node.observe_slots(False, True)
            assert node.slot_status()['alarm']
        now = 10.5
        assert node.arrive('a-d')
        now = 10.6
        if timing == 'late_write_error':
            node.state.db.execute('PRAGMA query_only=ON')
            with pytest.raises(sqlite3.OperationalError):
                node.observe_slots(False, True, age=.2)
            node.state.db.execute('PRAGMA query_only=OFF')
        elif timing == 'late':
            node.observe_slots(False, True, age=.2)  # same 10.4 loss, delivered after arrival
        assert node.slot_status()['alarm']
        node.observe_slots(True, True, age=.15)  # pre-arrival data cannot release the alarm
        node.observe_slots(False, True, age=.05)
        assert node.state.slot_alarm and not node.slot_status()['handoff_ready']
        assert node.handoff('early', node.state.mission_id, 'a-d') == 'rejected'
    with monitored(path) as node:
        node.state.reconcile('a-d', arrived=True)
        node.observe_slots(False, True)
        assert not node.slot_status()['handoff_ready']
        assert node.handoff('bad', node.state.mission_id, 'a-d') == 'rejected'
        node.observe_slots(True, True)
        node.observe_slots(False, True)
        assert node.handoff('ok', node.state.mission_id, 'a-d') == 'accepted'


def test_stop_request_stays_bound_until_terminal(tmp_path):
    from mission_manager.navigation_services import NavigationServices
    with monitored(tmp_path / 'db') as node:
        stopped = []
        bridge = NavigationServices(node, request_stop=stopped.append)
        bridge.dispatch_client.service_is_ready = lambda: True
        node.observe_slots(False, False)
        assert bridge.dispatch(node.claim_next_goal())
        gid = node.state.nav_goal_id
        bridge._poll()
        assert not stopped
        node.observe_slots(None, False)
        bridge._poll()
        node.observe_slots(False, False)
        bridge._poll()
        assert stopped == [gid, gid]
        assert node.claim_next_goal() is None


def test_alarm_clear_requires_commit_and_stable_samples_do_not_write(tmp_path):
    with monitored(tmp_path / 'db') as node:
        node.observe_slots(True, False)
        revision = node.state.revision
        node.observe_slots(True, False)
        assert node.state.revision == revision
        node.state.db.execute('PRAGMA query_only=ON')
        with pytest.raises(sqlite3.OperationalError):
            node.observe_slots(False, False)
        assert node.state.slot_alarm and not node.payload_ready()
        node.state.db.execute('PRAGMA query_only=OFF')
        node.observe_slots(False, False)
        assert node.state.revision == revision + 1 and node.payload_ready()


@pytest.mark.parametrize('age', [-.01, 1.1, float('nan')])
def test_invalid_sample_cannot_clear_a_persisted_alarm(tmp_path, age):
    with monitored(tmp_path / 'db') as node:
        node.observe_slots(True, False)
        assert node.state.slot_alarm
        node.observe_slots(False, False, age=age)
        assert node.state.slot_alarm
        assert node.slot_status()['occupied'] == [None, None]
        assert node.claim_next_goal() is None
        node.observe_slots(False, False)
        assert not node.state.slot_alarm and node.payload_ready()


def test_rewound_clock_requires_new_beam_sample(tmp_path, monkeypatch):
    now = [10.]
    monkeypatch.setattr('mission_manager.node.monotonic', lambda: now[0])
    with monitored(tmp_path / 'db') as node:
        node.observe_slots(False, False)
        assert node.payload_ready()
        now[0] = 9.9
        assert not node.payload_ready()
        now[0] = 10.1
        assert not node.payload_ready()
        node.observe_slots(False, False)
        assert node.payload_ready()


@pytest.mark.parametrize('recovered', [False, True])
def test_beams_sampled_before_arrival_cannot_verify_a_handoff(tmp_path, monkeypatch, recovered):
    now = [10.]
    monkeypatch.setattr('mission_manager.node.monotonic', lambda: now[0])
    with monitored(tmp_path / 'db') as node:
        node.observe_slots(False, False)
        boundary = NavigationDispatchBoundary(node)
        ticket = boundary.prepare_dispatch(node.claim_next_goal())
        assert boundary.submit_once(ticket, lambda _: None)
        now[0] = 10.5
        if recovered:
            assert boundary.report_dispatch_uncertain(ticket)
            check = node.begin_recovery_check()
            assert node.handle_recovery_observation(check, NavigationObservation.ARRIVED)
        else:
            assert boundary.observe(ticket, NavigationObservation.ARRIVED)
        now[0] = 10.6
        node.observe_slots(True, False, age=.2)  # sampled at 10.4, before arrival
        assert not node.slot_status()['handoff_ready']
        assert node.handoff('late', node.state.mission_id, 'a-p') == 'rejected'
        node.observe_slots(True, False, age=.05)
        assert node.handoff('fresh', node.state.mission_id, 'a-p') == 'accepted'

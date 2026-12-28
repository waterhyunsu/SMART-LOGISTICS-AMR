"""MOCK two-slot deliveries using the production manager and gateway."""
from types import SimpleNamespace

import pytest

from mission_manager.node import NavigationObservation
from mission_manager.web_gateway import WebMission
from test_bag_slots import monitored


@pytest.fixture
def clock(monkeypatch):
    now = [100.]
    monkeypatch.setattr('mission_manager.node.monotonic', lambda: now[0])
    return now


def gateway(node):
    sends = []
    service = SimpleNamespace(service_is_ready=lambda: True)
    nav = SimpleNamespace(dispatch_client=service, lookup_client=service, dispatch=sends.append)
    web = WebMission(node, nav, 'r', {'A', 'HOME'})
    node.optimizer.service_is_ready = lambda: True
    return web, sends


def deliver(node, web):
    mid = node.state.mission_id
    node.observe_slots(False, False)
    assert web.run(mid)['outcome'] == 'accepted'
    for step, sample in [('a-p', (True, False)), ('b-p', (True, True))]:
        web.advance()
        assert node.arrive(step)
        node.observe_slots(*sample)
        assert web.handoff(mid, step, step)['outcome'] == 'accepted'
    web.advance()
    assert node.arrive('a-d')
    node.observe_slots(True, True)


def wait(clock, web, seconds, pair=(True, True)):
    for _ in range(2 * seconds):
        clock[0] += .5
        web.manager.observe_slots(*pair)
        web.advance()
    return web.snapshot().get('unloading_alert')


def test_reminders_and_handoff_are_independent(clock, tmp_path):
    with monitored(tmp_path / 'db') as node:
        web, sends = gateway(node)
        deliver(node, web)
        assert not wait(clock, web, 29)
        staff = wait(clock, web, 1)
        assert staff['elapsed_sec'] == 30 and staff['level'] == 'staff'
        assert staff['target_slot'] == 1 and staff['step_id'] == 'a-d'
        assert staff == web.snapshot()['unloading_alert']
        assert wait(clock, web, 29)['alert_id'] == staff['alert_id']
        control = wait(clock, web, 1)
        assert control['elapsed_sec'] == 60 and control['level'] == 'control'
        assert control['alert_id'] != staff['alert_id']
        assert node.state.db.execute('SELECT COUNT(*) FROM unloading_alerts').fetchone() == (2,)
        assert len(sends) == 3
        node.observe_slots(False, True)
        assert 'unloading_alert' not in web.snapshot()
        assert not wait(clock, web, 60, (False, True))
        assert len(sends) == 3
        for _ in range(2):
            assert web.handoff(node.state.mission_id, 'a-d', 'ack')['outcome'] == 'accepted'
        web.advance()
        assert len(sends) == 4
        assert node.arrive('b-d')
        node.observe_slots(False, True)
        assert wait(clock, web, 30, (False, True))['target_slot'] == 2


@pytest.mark.parametrize('fault', ['unknown', 'wrong', 'gap', 'stale', 'out_of_order', 'empty'])
def test_bad_sample_even_between_polls_breaks_interval(clock, tmp_path, fault):
    with monitored(tmp_path / 'db') as node:
        web, sends = gateway(node)
        deliver(node, web)
        assert not wait(clock, web, 29)
        if fault == 'gap':
            clock[0] += 1
        elif fault in ('stale', 'out_of_order'):
            node.observe_slots(True, True, age=1 if fault == 'stale' else .1)
        else:
            node.observe_slots(*{'unknown': (None, True), 'wrong': (True, False),
                                 'empty': (False, True)}[fault])
        node.observe_slots(True, True)
        assert not wait(clock, web, 29)
        assert wait(clock, web, 1)['level'] == 'staff'
        assert len(sends) == 3
        clock[0] += 1
        assert 'unloading_alert' not in web.snapshot()


def test_restart_reuses_alert_id_after_reconciliation(clock, tmp_path):
    with monitored(tmp_path / 'db') as node:
        web, sends = gateway(node)
        deliver(node, web)
        original = wait(clock, web, 30)
    clock[0] += 500
    with monitored(tmp_path / 'db') as node:
        web, sends = gateway(node)
        assert 'unloading_alert' not in web.snapshot()
        check = node.begin_recovery_check()
        assert node.handle_recovery_observation(check, NavigationObservation.ARRIVED)
        assert not wait(clock, web, 61)
        assert web.run(node.state.mission_id)['outcome'] == 'accepted'
        node.observe_slots(True, True)
        assert not wait(clock, web, 29)
        assert wait(clock, web, 1) == original
        assert node.state.db.execute('SELECT COUNT(*) FROM unloading_alerts').fetchone() == (1,)
        assert not sends


def test_db_failure_does_not_move_or_invent_reminder(clock, tmp_path):
    with monitored(tmp_path / 'db') as node:
        web, sends = gateway(node)
        deliver(node, web)
        node.state.db.execute('PRAGMA query_only=ON')
        assert not wait(clock, web, 30)
        node.state.db.execute('PRAGMA query_only=OFF')
        assert wait(clock, web, 1)['level'] == 'staff'
        assert len(sends) == 3 and node.state.waiting


def test_only_fresh_complete_post_arrival_pair_is_observed(clock, tmp_path):
    with monitored(tmp_path / 'db') as node:
        web, sends = gateway(node)
        node.observe_slots(False, False)
        assert web.run(node.state.mission_id)['outcome'] == 'accepted'
        web.advance()
        assert 'observed_after_arrival' not in web.snapshot()['bag_slots']
        assert node.arrive('a-p')
        assert not web.snapshot()['bag_slots']['observed_after_arrival']
        node.observe_slots(False, False, age=.1)
        assert not web.snapshot()['bag_slots']['observed_after_arrival']
        node.observe_slots(False, None)
        assert not web.snapshot()['bag_slots']['observed_after_arrival']
        node.observe_slots(False, False)
        assert web.snapshot()['bag_slots']['observed_after_arrival']
        assert not wait(clock, web, 61, (False, False))
        assert len(sends) == 1
        clock[0] += 1
        assert not web.snapshot()['bag_slots']['observed_after_arrival']


def test_failure_during_promotion_never_shows_an_outdated_level(clock, tmp_path):
    with monitored(tmp_path / 'db') as node:
        web, sends = gateway(node)
        deliver(node, web)
        assert wait(clock, web, 59)['level'] == 'staff'
        node.state.db.execute('PRAGMA query_only=ON')
        assert not wait(clock, web, 1)
        node.state.db.execute('PRAGMA query_only=OFF')
        assert wait(clock, web, 1)['level'] == 'control'
        assert len(sends) == 3


def test_unloaded_at_35s_never_escalates_while_waiting_for_staff(clock, tmp_path):
    with monitored(tmp_path / 'db') as node:
        web, sends = gateway(node)
        deliver(node, web)
        assert wait(clock, web, 35)['level'] == 'staff'
        node.observe_slots(False, True)
        assert not wait(clock, web, 30, (False, True))
        assert node.state.db.execute('SELECT level FROM unloading_alerts').fetchall() == [('staff',)]
        assert web.snapshot()['bag_slots']['handoff_ready']
        assert node.state.waiting and len(sends) == 3

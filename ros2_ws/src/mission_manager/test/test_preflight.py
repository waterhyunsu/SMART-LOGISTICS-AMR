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
        return SimpleNamespace(angle_min=-pi, angle_increment=2*pi/n, range_min=.16,
                               range_max=8., ranges=[float('inf') if blocked and
                               abs(i*360/n-180) < 4 else 2. for i in range(n)])
    before = [scan_bins(scan(n, False)) for n in (233, 234)*4]
    after = [scan_bins(scan(n, True)) for n in (234, 233)*4]
    assert lost_sectors(before, before) == []
    assert 0 in lost_sectors(before, after)
    assert 90 not in lost_sectors(before, after)


def test_invalid_scan_does_not_pass():
    from mission_manager.preflight import scan_bins
    frame = SimpleNamespace(angle_min=0., angle_increment=.02,
                            range_min=.16, range_max=8., ranges=[float('nan')]*314)
    assert not scan_bins(frame)
    frame.ranges = [0., .1, 9., 1., float('inf')]
    assert list(scan_bins(frame).values()) == [1.]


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

"""Onboard interlocks use no serial device or command publisher."""
import os
import pty
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from . import onboard_supervision as live
from .direct_owner import Terminal
from .direct_inputs import _LIVE_CHECKS


def test_terminal_watch_requires_new_input_and_latches_disconnect():
    master, slave = pty.openpty()
    try:
        with Terminal(os.ttyname(slave)) as terminal:
            os.write(master, b'SF75\n')
            assert not terminal.attended('F75')
            assert not terminal.attended('F75')
            os.write(master, b'SF75\n')
            assert terminal.attended('F75')
            assert terminal.attended('F75')
            os.close(master)
            master = None
            with pytest.raises((OSError, ValueError)):
                terminal.attended('F75')
    finally:
        os.close(slave)
        if master is not None:
            os.close(master)


def test_onboard_drains_ready_replies_without_waiting_for_more(monkeypatch):
    import rclpy
    from . import direct_owner

    calls, pending = [], list(live.NODES)
    executor, node = Mock(), Mock()
    monkeypatch.setattr(rclpy, 'get_global_executor', lambda: executor)
    now = [0]
    monkeypatch.setattr(direct_owner, 'time', NS(monotonic_ns=lambda: now[0]))

    def one(timeout_sec):
        calls.append(timeout_sec)
        now[0] += 100_000
        if pending:
            pending.pop()

    executor.spin_once.side_effect = one
    states = Mock()
    states.next_query_ns.return_value = None
    states.pending.side_effect = lambda: bool(pending)
    with direct_owner._owner_callbacks(node, states=states) as spin:
        spin()
        assert not pending
        assert calls[0] == .001 and not any(calls[1:])
        assert len(calls) == len(live.NODES)
        states.tick.assert_called_once_with()
        assert now[0] <= 9_000_000
        calls.clear()
        executor.spin_once.side_effect = lambda timeout_sec: now.__setitem__(0, now[0]+10_000_000)
        before = now[0]
        spin()
        assert now[0] - before == 10_000_000
    executor.remove_node.assert_called_once_with(node)


@pytest.mark.parametrize('late_reply', [False, True])
def test_onboard_does_not_skip_a_query_just_before_40ms(monkeypatch, late_reply):
    import rclpy
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from . import direct_owner

    states = live.States.__new__(live.States)
    states.node, states.clients = Mock(), {name: Mock() for name in live.NODES}
    states.node.count_services.return_value = 1
    states.good = states.last_query = start = 1_000_000_000
    states.batch = None
    if late_reply:
        jobs = [Mock() for _ in live.NODES]
        for job in jobs:
            job.done.return_value = True
            job.result.return_value = GetState.Response(current_state=State(id=3))
        jobs[-1].done.return_value = False
        states.good, states.batch = start - 40_000_000, (start, jobs)
    for client in states.clients.values():
        client.call_async.return_value.done.return_value = False

    # After a late previous batch, cycle 745 finished its six callbacks
    # 39.688 ms after sending. The next board cycle began at 59.671 ms.
    now = [start + 39_588_000]
    clock = NS(monotonic_ns=lambda: now[0])
    monkeypatch.setattr(direct_owner, 'time', clock)
    monkeypatch.setattr(live, 'time', clock)
    waits = []

    def spin_once(timeout_sec):
        waits.append(round(timeout_sec * 1e9))
        if len(waits) <= 6:
            now[0] = start + 39_688_000
            if late_reply and len(waits) == 6:
                jobs[-1].done.return_value = True
        else:
            now[0] += waits[-1]

    executor = NS(add_node=lambda node: False, spin_once=spin_once)
    monkeypatch.setattr(rclpy, 'get_global_executor', lambda: executor)
    with direct_owner._owner_callbacks(states.node, states=states) as spin:
        spin()
    assert states.last_query == start + 40_000_000
    assert states.fresh() and states.good == start
    assert all(c.call_async.call_count == 1 for c in states.clients.values())
    assert 312_000 in waits and max(waits) <= 1_000_000
    assert now[0] <= start + 39_588_000 + 9_000_000
    assert len(waits) < 48  # A missing reply must not cause a busy poll.
    now[0] = start + 100_000_000
    assert not states.fresh()


def test_repoll_when_40ms_elapsed_during_sensor_collection(monkeypatch):
    states = live.States.__new__(live.States)
    states.node, states.clients = Mock(), {name: Mock() for name in live.NODES}
    states.node.count_services.return_value = 1
    states.good = states.last_query = start = 1_000_000_000
    states.batch = None
    now = [start + 38_000_000]
    monkeypatch.setattr(live, 'time', NS(monotonic_ns=lambda: now[0]))
    states.tick()
    assert states.batch is None
    now[0] = start + 40_000_001
    assert states.fresh() and states.good == start
    assert states.last_query == now[0]
    assert all(c.call_async.call_count == 1 for c in states.clients.values())


def test_onboard_query_stays_at_most_25hz_and_uses_original_start(monkeypatch):
    states = live.States.__new__(live.States)
    states.node, states.clients = Mock(), {name: Mock() for name in live.NODES}
    states.node.count_services.return_value = 1
    states.good = states.batch = states.last_query = None
    now = [1_000_000_000]
    monkeypatch.setattr(live, 'time', NS(monotonic_ns=lambda: now[0]))
    states.tick()
    assert states.batch[0] == now[0]
    for job in states.batch[1]:
        job.done.return_value = False
    now[0] += 40_000_000
    states.tick()
    assert states.pending() and states.batch[0] == 1_000_000_000
    states.batch = None
    states.tick()
    assert states.last_query == now[0]
    states.batch = None
    now[0] += 39_999_999
    states.tick()
    assert states.batch is None


def test_nav_samples_deadline_and_inactive():
    from lifecycle_msgs.srv import GetState
    from lifecycle_msgs.msg import State
    jobs = [Mock() for _ in live.NODES]
    for f in jobs:
        f.done.return_value = True
        f.result.return_value = GetState.Response(current_state=State(id=3))
    assert live.active(jobs, 100, 80_000_100)
    assert not live.active(jobs, 100, 100_000_100)
    assert not live.active(jobs[:-1], 100, 110)
    jobs[0].result.return_value.current_state.id = 2
    assert not live.active(jobs, 100, 110)


def test_repoll_when_late_get_state_completes_during_spin(monkeypatch):
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState

    states = live.States.__new__(live.States)
    states.node = Mock()
    states.node.count_services.return_value = 1
    states.clients = {name: Mock() for name in live.NODES}
    for client in states.clients.values():
        client.service_is_ready.return_value = True
        client.call_async.side_effect = lambda _: Mock()
    start = 1_000_000_000
    states.good = start - 40_000_000
    states.last_query = start
    jobs = [Mock() for _ in live.NODES]
    for job in jobs:
        job.done.return_value = True
        job.result.return_value = GetState.Response(current_state=State(id=3))
    states.batch = start, jobs
    last = jobs[live.NODES.index('collision_monitor')]
    last.done.return_value = False
    now = [start + 40_000_000]
    monkeypatch.setattr(live, 'time', NS(monotonic_ns=lambda: now[0]))
    states.tick()
    assert states.fresh() and states.good == start - 40_000_000
    assert not any(c.call_async.called for c in states.clients.values())
    last.done.return_value = True
    now[0] += 1_000_000
    assert states.fresh() and states.good == start
    assert states.batch is not None and states.batch[0] == now[0]
    assert all(c.call_async.call_count == 1 for c in states.clients.values())
    for future in states.batch[1]:
        future.done.return_value = False
    now[0] = start + 100_000_000
    assert not states.fresh() and states.good == start


def test_finished_inactive_batch_vetoes_before_next_timer(monkeypatch):
    states = live.States.__new__(live.States)
    states.good, states.batch = 100, (40_000_100, [Mock() for _ in live.NODES])
    monkeypatch.setattr(live, 'time', NS(monotonic_ns=lambda: 50_000_100))
    monkeypatch.setattr(live, 'active', lambda *args: False)
    assert not states.fresh()
    assert states.good is None


def test_partial_inactive_batch_immediately_revokes_prior_snapshot(monkeypatch):
    import rclpy
    from . import direct_owner
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState

    states = live.States.__new__(live.States)
    jobs = [Mock() for _ in live.NODES]
    for job in jobs:
        job.done.return_value = False
    states.good, states.batch = 100, (40_000_100, jobs)
    monkeypatch.setattr(live, 'time', NS(monotonic_ns=lambda: 50_000_100))
    assert states.fresh()  # No contradictory reply; original snapshot is still fresh.
    monkeypatch.setattr(direct_owner, 'time', live.time)
    jobs[0].result.return_value = GetState.Response(current_state=State(id=2))
    waits = []

    def spin_once(timeout_sec):
        waits.append(timeout_sec)
        jobs[0].done.return_value = True

    executor = NS(add_node=lambda node: False, spin_once=spin_once)
    monkeypatch.setattr(rclpy, 'get_global_executor', lambda: executor)
    with direct_owner._owner_callbacks(None, states=states) as spin:
        spin()
    assert len(waits) < 48 and not any(waits[1:])
    assert not states.fresh()
    assert states.good is None and states.batch is not None
    for job in jobs[1:]:
        job.done.return_value = True
        job.result.return_value = GetState.Response(current_state=State(id=3))
    assert not states.fresh()
    assert states.good is None and states.batch is None


def test_unowned_status_is_not_idle():
    from action_msgs.msg import GoalStatus, GoalStatusArray
    sample = GoalStatus(status=2)
    sample.goal_info.goal_id.uuid = list(range(16))
    msg = GoalStatusArray(status_list=[sample])
    book = live.ActionWatch()
    with pytest.raises(ValueError):
        book.receive(live.STATUS, msg)
    book = live.ActionWatch()
    book.sent = bytes(range(16)).hex()
    book.receive(live.STATUS, msg)
    assert not book.idle()
    book.receive(live.STATUS, GoalStatusArray())
    assert not book.idle()
    sample.status = 4
    book.receive(live.STATUS, msg)
    assert book.idle()
    sample.status = 2
    with pytest.raises(ValueError):
        book.receive(live.STATUS, msg)


def test_single_frame_never_issues_motor_or_stop_proof(monkeypatch):
    from .direct_inputs import LocalizedFrame
    from .field_sensors import SensorSnapshot
    from .nav2_transport import TransportSnapshot
    from . import direct_inputs
    from .test_direct_inputs import WALL, wheel_pose
    from .direct_owner import _supervision
    clock = NS(monotonic_ns=lambda: 10_000_000_000, time_ns=lambda: WALL)
    monkeypatch.setattr(live, 'time', clock)
    monkeypatch.setattr(direct_inputs, 'time', clock)
    gid = b'o'*16
    peers = b'c'*16, b's'*16
    node = Mock()
    node.count_clients.return_value = 2
    node.get_name.return_value = 'local_owner'
    node.get_namespace.return_value = '/'
    node.get_client_names_and_types_by_node.return_value = [
        ('/navigate_to_pose/_action/send_goal', ['nav2_msgs/action/NavigateToPose_SendGoal'])]
    node.count_publishers.return_value = 0
    node.get_clock.return_value.ros_time_is_active = False
    node.get_parameter.return_value.value = False
    watch = live.OnboardSupervisor(node, peers)
    watch.states = Mock()
    watch.states.fresh.return_value = True
    terminal = Mock()
    terminal.attended.return_value = True
    odom = wheel_pose()
    context = None, odom, gid
    r = Mock(revision='rev', _device_frame=True, _node=node)
    r._device._direct = True
    r._device._channel.fileno.return_value = 4
    r._device._proof_channel.fileno.return_value = 5
    r._sensors.paired_ready.return_value = True
    r._area.current.return_value = True
    r._transport.available.return_value = True
    r._transport.status_gid = peers[1]
    r._output_ok.return_value = True
    r._output_gid = peers[0]
    r.owner._ledger.logistics_claim.return_value = None
    r._link.oldest_ns.return_value = 9_990_000_000
    pose = LocalizedFrame(NS(), odom, gid)
    sensors = SensorSnapshot(9.9, 9.99, 11.71, 0, True, gid)
    dispatch = TransportSnapshot(None, peers[1], 'idle', False, False)
    def take():
        watch.stage(r, terminal, 'F75', context, pose, sensors, dispatch)
        return watch(context)[0]
    result = take()
    assert result['stamp'] == 9.99 and result['revision'] == 'rev'
    assert all(result[key] is True for key in _LIVE_CHECKS)
    assert not {'brake_verified', 'comm_loss_verified'} & result.keys()
    watch.stage(r, terminal, 'F75', context, pose, sensors, dispatch)
    obs, replan = _supervision(direct_inputs.direct_frame_reader(watch), context, sensors, dispatch)
    assert replan is None and obs.idle() and obs.stamp == sensors.feedback_stamp
    assert obs.stop_blockers() == ('brake_unverified', 'comm_loss_unverified')
    r._device.approve_motor.assert_not_called()
    with pytest.raises(ValueError):
        watch(context)
    terminal.attended.return_value = False
    r.owner._ledger.logistics_claim.return_value = {'mission_id': 'm'}
    node.count_clients.return_value = 3
    r._link.oldest_ns.return_value = None
    sensors = SensorSnapshot(9.9, 9.99, 11.71, 1, True, gid)
    watch.states.fresh.return_value = False
    pose = None
    result = take()
    for key in ('supervised', 'clearance', 'clock_ok', 'localized', 'logistics_idle',
                'navigation_ready', 'no_active_goal', 'no_pending_dispatch'):
        assert result[key] is False
    watch.stage(r, terminal, 'F75', context, pose, sensors, dispatch)
    with pytest.raises(ValueError):
        watch(('a'*32, odom, gid))
    with pytest.raises(ValueError):
        watch(context)


def test_dispatch_recorded_before_accepted_status_not_on_reservation():
    from .nav2_transport import TransportSnapshot
    from action_msgs.msg import GoalStatus, GoalStatusArray
    peers = b'c'*16, b's'*16
    watch = live.OnboardSupervisor(None, peers)
    uid = 'ab'*16
    watch.dispatched(uid, TransportSnapshot(None, peers[1], 'idle', False, False))
    assert watch.actions.sent is None
    sent = TransportSnapshot(uid, peers[1], 'pending', True, True)
    with pytest.raises(ValueError):
        watch.dispatched('ef'*16, sent)
    watch.dispatched(uid, sent)
    sample = GoalStatus(status=1)
    sample.goal_info.goal_id.uuid = list(bytes.fromhex(uid))
    watch.actions.receive(live.STATUS, GoalStatusArray(status_list=[sample]))
    assert not watch.actions.idle()


def test_only_native_bt_and_local_goal_clients():
    n = Mock()
    n.get_name.return_value = 'owner'
    n.get_namespace.return_value = '/'
    n.count_clients.return_value = 2
    n.count_publishers.return_value = 0
    service = [('/navigate_to_pose/_action/send_goal', ['nav2_msgs/action/NavigateToPose_SendGoal'])]
    n.get_client_names_and_types_by_node.return_value = service
    assert live.only_owner(n)
    n.count_publishers.return_value = 1
    assert not live.only_owner(n)
    n.count_publishers.return_value = 0
    n.get_client_names_and_types_by_node.side_effect = lambda name, ns: service if name == 'owner' else []
    assert not live.only_owner(n)


def test_parallel_active_follow_path_is_not_an_owned_trip():
    from action_msgs.msg import GoalStatus, GoalStatusArray

    book = live.ActionWatch()
    book.sent = 'a'*32

    def status(uid):
        s = GoalStatus(status=2)
        s.goal_info.goal_id.uuid = [uid]*16
        return GoalStatusArray(status_list=[s])

    book.receive('/follow_path/_action/status', status(1))
    with pytest.raises(ValueError):
        book.receive('/follow_path/_action/status', status(2))

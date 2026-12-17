"""Transport retries retain the same event while the simulation clock is paused."""
from time import monotonic
from unittest.mock import Mock
from uuid import uuid4

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.task import Future

from amr_navigation.gate1_mock import DNavigationNode, DispatchRecord, SimpleTicket


@pytest.fixture
def d_node():
    rclpy.init(args=['--ros-args', '-r', f'__ns:=/test_retry_{uuid4().hex}',
                     '-p', 'use_sim_time:=true'])
    node = DNavigationNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_report_timeout_releases_old_request_without_advancing_queue(d_node, monkeypatch):
    client = d_node.report_cli
    monkeypatch.setattr(client, 'service_is_ready', lambda: True)
    send = Mock(wraps=client.call_async)
    release = Mock(wraps=client.remove_pending_request)
    monkeypatch.setattr(client, 'call_async', send)
    monkeypatch.setattr(client, 'remove_pending_request', release)
    request = d_node.ReportGoalEvent.Request(event_seq=7)
    d_node.outbox.append(('SUCCEEDED', request))
    d_node._flush_outbox()
    old = d_node.inflight
    d_node.inflight_at = monotonic() - 4
    d_node._flush_outbox()
    release.assert_called_once_with(old)
    assert d_node.inflight is not old
    assert [call.args for call in send.call_args_list] == [(request,), (request,)]
    d_node._on_report_done(old, 'SUCCEEDED', request)
    assert d_node.outbox == [('SUCCEEDED', request)]


def test_report_retries_send_error_on_steady_clock(d_node, monkeypatch):
    client = d_node.report_cli
    monkeypatch.setattr(client, 'service_is_ready', lambda: True)
    retry = Future()
    send = Mock(side_effect=[RuntimeError('transport unavailable'), retry])
    monkeypatch.setattr(client, 'call_async', send)
    request = d_node.ReportGoalEvent.Request(event_seq=8)
    d_node.outbox.append(('ACCEPTED', request))
    d_node._flush_outbox()
    assert d_node.inflight is None
    with SingleThreadedExecutor() as executor:
        executor.add_node(d_node)
        deadline = monotonic() + 2
        while send.call_count < 2 and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
    assert d_node.get_clock().now().nanoseconds == 0
    assert d_node.inflight is retry and send.call_count == 2
    assert [call.args for call in send.call_args_list] == [(request,), (request,)]
    retry.set_result(d_node.ReportGoalEvent.Response(handled=True))
    assert not d_node.outbox and d_node.sent_count == 0


def test_lifecycle_send_error_clears_cached_active(d_node, monkeypatch):
    disp = d_node.disp
    disp._set_lifecycle(monotonic(), 'active')
    monkeypatch.setattr(disp.client, 'server_is_ready', lambda: True)
    monkeypatch.setattr(disp.state_client, 'service_is_ready', lambda: True)
    next_query = Future()
    monkeypatch.setattr(disp.state_client, 'call_async',
                        Mock(side_effect=[RuntimeError('transport unavailable'), next_query]))
    disp._poll_lifecycle()
    assert disp._lc_future is None and not disp.nav2_ready()[0]
    disp._poll_lifecycle()
    assert disp._lc_future is next_query and not disp.nav2_ready()[0]


def test_acceptance_watchdog_expires_with_no_sim_clock(d_node):
    gid = uuid4().hex
    disp = d_node.disp
    record = DispatchRecord(SimpleTicket(None, gid), 'SENT', monotonic() - disp.accept_timeout - 1)
    disp.records[gid] = record
    with SingleThreadedExecutor() as executor:
        executor.add_node(d_node)
        deadline = monotonic() + 2
        while record.state == 'SENT' and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
    assert record.state == 'UNCERTAIN' and record.detail == 'ACCEPT_TIMEOUT'
    assert d_node.sent_count == 0


def test_result_request_send_error_keeps_accepted_goal_unknown(d_node):
    gid = uuid4().hex
    disp = d_node.disp
    ticket = SimpleTicket(None, gid)
    disp.records[gid] = DispatchRecord(ticket, 'SENT', monotonic())
    handle = Mock(accepted=True)
    handle.goal_id.uuid = bytes.fromhex(gid)
    handle.get_result_async.side_effect = RuntimeError('result request unavailable')
    future = Future()
    future.set_result(handle)
    events = []
    disp.on_event = lambda ticket, event, detail, error: events.append(event)
    disp._on_goal_response(gid, future)
    assert events == ['ACCEPTED', 'UNCERTAIN']
    observation, no_pending, detail = disp.inspect(gid)
    assert observation.name == 'UNKNOWN' and not no_pending
    assert disp.has_pending() and 'result request unavailable' in detail


@pytest.mark.parametrize(('terminal', 'error'), [('ABORTED', 0), ('ABORTED', 9000), ('CANCELED', 0)])
def test_unconfirmed_stop_retains_goal_and_blocks_new_dispatch(d_node, monkeypatch, terminal, error):
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose

    disp = d_node.disp
    gid = uuid4().hex
    ticket = SimpleTicket(None, gid)
    disp.records[gid] = DispatchRecord(ticket, 'ACTIVE', monotonic())
    report = Mock()
    disp.on_event = report
    reply = Future()
    reply.set_result(NavigateToPose.Impl.GetResultService.Response(
        status=getattr(GoalStatus, 'STATUS_' + terminal), result=NavigateToPose.Result(error_code=error)))
    disp._on_result(gid, reply)
    observation, no_pending, detail = disp.inspect(gid)
    report.assert_called_once_with(ticket, terminal, detail, error)
    assert observation.name == 'UNKNOWN' and not no_pending
    monkeypatch.setattr(disp, 'nav2_ready', lambda: (True, 'ok'))
    assert not disp.ready_for(Mock(waypoint_id='HOME'))[0]
    assert d_node.sent_count == 0


@pytest.mark.parametrize('field,value', [
    ('nav_goal_id', 'a' * 32 + '\n'),
    ('mission_id', '  '),
    ('attempt_id', '  '),
    ('step_id', ''),
])
def test_invalid_dispatch_context_is_rejected_before_reserving_ids(d_node, field, value):
    request = d_node.DispatchGoal.Request(
        mission_id='mission', step_id='pickup', plan_version=1, waypoint_id='A',
        attempt_id='attempt', nav_goal_id=uuid4().hex)
    setattr(request, field, value)
    response = d_node.on_dispatch(request, d_node.DispatchGoal.Response())
    assert response.result == response.RESULT_INVALID
    assert not d_node.contexts and not d_node.attempts and d_node.sent_count == 0


def test_mismatched_rejection_cannot_release_an_attempt(d_node):
    from rclpy.action.client import ClientGoalHandle
    from nav2_msgs.action import NavigateToPose
    from unique_identifier_msgs.msg import UUID

    gid = uuid4().hex
    disp = d_node.disp
    disp.records[gid] = DispatchRecord(SimpleTicket(None, gid), 'SENT', monotonic())
    reply = Future()
    reply.set_result(ClientGoalHandle(
        disp.client, UUID(uuid=list(uuid4().bytes)),
        NavigateToPose.Impl.SendGoalService.Response(accepted=False)))
    disp._on_goal_response(gid, reply)
    observation, no_pending, _ = disp.inspect(gid)
    assert observation.name == 'UNKNOWN' and not no_pending and disp.has_pending()


def test_success_with_nav2_error_cannot_confirm_arrival(d_node):
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose

    gid = uuid4().hex
    disp = d_node.disp
    disp.records[gid] = DispatchRecord(SimpleTicket(None, gid), 'ACTIVE', monotonic())
    events = []
    disp.on_event = lambda ticket, event, detail, error: events.append((event, error))
    reply = Future()
    reply.set_result(NavigateToPose.Impl.GetResultService.Response(
        status=GoalStatus.STATUS_SUCCEEDED, result=NavigateToPose.Result(error_code=103)))
    disp._on_result(gid, reply)
    assert events == [('UNCERTAIN', 103)]
    observation, no_pending, _ = disp.inspect(gid)
    assert observation.name == 'UNKNOWN' and not no_pending and disp.has_pending()


def test_cancel_send_failure_keeps_goal_active_and_retryable(d_node):
    gid = uuid4().hex
    disp = d_node.disp
    handle = Mock()
    handle.cancel_goal_async.side_effect = [RuntimeError('cancel transport failed'), Future()]
    disp.records[gid] = DispatchRecord(SimpleTicket(None, gid), 'ACTIVE', monotonic(), handle)
    assert not disp.cancel(gid)
    assert disp.has_pending() and not disp.inspect(gid)[1]
    assert disp.cancel(gid)
    assert disp.has_pending() and not disp.inspect(gid)[1]

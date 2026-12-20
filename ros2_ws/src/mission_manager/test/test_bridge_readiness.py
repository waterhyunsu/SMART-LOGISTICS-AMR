"""No ROS graph. Drive A's timer and D's report callback in adversarial orders."""
from concurrent.futures import Future
from contextlib import closing
import sqlite3
from time import monotonic
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from action_msgs.srv import CancelGoal
from logistics_msgs.srv import DispatchGoal, LookupGoal, ReportGoalEvent

from mission_manager import no_load_bridge
from mission_manager.navigation_commands import Conditions, NavigationError
from test_command_cancel import Client
from test_command_exchange import event, receipt
from test_robot_owner import MAP, submit


@pytest.fixture
def dispatched(tmp_path, monkeypatch, request):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    f = SimpleNamespace(approved=True, now=10., cancel=Client())
    monkeypatch.setattr(no_load_bridge, 'monotonic', lambda: f.now)
    node = Mock()
    f.endpoints = [SimpleNamespace(endpoint_gid=b'a'*16)]
    node.get_publishers_info_by_topic.return_value = f.endpoints
    clients = {DispatchGoal: Client(), LookupGoal: Client(), CancelGoal: f.cancel}
    f.dispatch = clients[DispatchGoal]
    node.create_client.side_effect = lambda srv, name: clients[srv]

    def sample():
        return Conditions(stamp=monotonic(), pose=(0, 0, 0), hardware=True, navigation=True,
                          approved=f.approved, stopped=True)

    options = getattr(request, 'param', {})
    with closing(no_load_bridge.NoLoadBridge(node, tmp_path / 'a.db', sample, MAP,
                                            timeout=6., **options)) as bridge:
        f.a, f.poll = bridge.commands, bridge._poll
        submit(f.a)
        f.poll()
        f.permits = bridge.permits_dispatch
        f.first = bridge._exchange

        def receive():
            f.dispatch.reply.set_result(receipt(bridge._exchange))
            f.poll()

        def report(name, seq, target=None):
            msg = event(target or bridge._exchange, name, seq)
            return bridge._report(msg, ReportGoalEvent.Response()).handled

        f.report, f.receive = report, receive
        yield f


@pytest.fixture
def flow(dispatched):
    dispatched.receive()
    return dispatched


@pytest.mark.parametrize('key,value', [
    ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET'),
    ('ROS_STATIC_PEERS', 'peer'),
    ('ROS_DISCOVERY_SERVER', 'server'),
    ('ROS_LOCALHOST_ONLY', '1'),
])
def test_nonisolated_a_never_constructs_clients(monkeypatch, key, value, tmp_path):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    monkeypatch.setenv(key, value)
    node = Mock()
    with pytest.raises(RuntimeError, match='isolated'):
        no_load_bridge.NoLoadBridge(node, tmp_path / 'a.db', Mock(), MAP)
    node.create_client.assert_not_called()


def navigating(f):
    assert f.report('ACCEPTED', 1)
    assert f.a.context()['can_cancel']


def test_only_current_pre_acceptance_ticket_is_dispatchable(dispatched):
    f = dispatched
    req = f.first.request()
    assert f.permits(req, MAP)
    assert not f.permits(req, 'other-version')
    other = f.first.request()
    other.attempt_id = 'other'
    assert not f.permits(other, MAP)
    f.now += 6.
    assert not f.permits(req, MAP)
    assert f.a.get('A')['state'] == 'REVIEW'


def test_no_second_dispatch_after_receipt(flow):
    assert not flow.permits(flow.first.request(), MAP)


def test_timer_latches_lost_approval_even_without_http_reads(flow):
    navigating(flow)
    flow.approved = False
    flow.poll()
    flow.approved = True
    assert not flow.report('SUCCEEDED', 2)
    assert flow.a.get('A')['state'] == 'REVIEW'
    assert not flow.a.context()['ready']


@pytest.mark.parametrize('terminal', ['SUCCEEDED', 'CANCELED'])
def test_cancellation_checks_approval_at_terminal_event_between_ticks(flow, terminal):
    navigating(flow)
    assert flow.a.cancel('A')['state'] == 'CANCELING'
    flow.approved = False
    flow.report(terminal, 2)
    flow.approved = True
    flow.poll()
    assert flow.a.get('A')['state'] == 'REVIEW'


def test_new_queue_entry_never_inherits_old_handle_after_manual_recovery(flow):
    navigating(flow)
    flow.approved = False
    assert flow.a.get('A')['state'] == 'REVIEW'
    flow.approved = True
    assert flow.a.confirm_idle('A', approved=True, no_active_goal=True, no_pending_dispatch=True)
    assert submit(flow.a, 'B')['state'] == 'ACCEPTED'
    # B is queued but the executor has not yet replaced A's exchange.
    assert not flow.a.context()['can_cancel']
    with pytest.raises(NavigationError, match='cancel_unavailable') as error:
        flow.a.cancel('B')
    assert error.value.status == 409
    assert flow.a.get('B')['state'] == 'ACCEPTED'
    assert not flow.cancel.messages


def test_replaced_odometry_publisher_keeps_slot_blocked(flow):
    navigating(flow)
    assert flow.a.cancel('A')['state'] == 'CANCELING'
    flow.endpoints[0].endpoint_gid = b'b'*16
    flow.poll()
    assert flow.a.get('A')['state'] == 'REVIEW'


def test_late_acceptance_cannot_beat_timer_after_dispatch_receipt(flow):
    flow.now += 6.
    flow.report('ACCEPTED', 1)
    flow.poll()
    assert flow.a.get('A')['state'] == 'REVIEW'
    assert not flow.report('SUCCEEDED', 2)


def test_missing_result_holds_once_without_http_or_resending(flow, tmp_path):
    navigating(flow)
    flow.now += 29.
    assert flow.report('ACCEPTED', 2)  # repeated acceptance cannot extend the wait
    flow.now += 1.
    flow.poll()
    with closing(sqlite3.connect(tmp_path / 'a.db')) as db:
        assert db.execute("SELECT state FROM navigation_commands").fetchone() == ('REVIEW',)
    assert not flow.report('SUCCEEDED', 3)
    assert submit(flow.a)['state'] == 'REVIEW'
    assert flow.a.context()['blocked_reason'] == 'review'
    flow.poll()
    assert len(flow.dispatch.messages) == 1
    assert not flow.cancel.messages


@pytest.mark.parametrize('first', ['context', 'get', 'cancel', 'result'])
def test_expiry_cannot_be_bypassed_between_timer_ticks(flow, first):
    navigating(flow)
    flow.now += 30.
    if first == 'context':
        assert flow.a.context()['blocked_reason'] == 'review'
    elif first == 'get':
        assert flow.a.get('A')['state'] == 'REVIEW'
    elif first == 'cancel':
        with pytest.raises(NavigationError, match='cancel_unavailable'):
            flow.a.cancel('A')
    else:
        assert not flow.report('SUCCEEDED', 2)
    assert not flow.report('SUCCEEDED', 3)
    assert flow.a.get('A')['state'] == 'REVIEW'
    assert not flow.cancel.messages


@pytest.mark.parametrize('dispatched', [{'result_timeout': 2.}], indirect=True)
@pytest.mark.parametrize('receipt_first', [True, False])
def test_result_deadline_starts_only_after_both_confirmations(dispatched, receipt_first):
    f = dispatched
    if receipt_first:
        f.receive()
    else:
        assert f.report('ACCEPTED', 1)
    f.now += 5.
    if receipt_first:
        navigating(f)
    else:
        f.receive()
    f.now += 1.
    f.poll()
    assert f.a.get('A')['state'] == 'NAVIGATING'
    f.now += 1.
    assert not f.report('SUCCEEDED', 2)
    assert f.a.get('A')['state'] == 'REVIEW'


def test_late_receipt_cannot_release_an_early_success(dispatched):
    assert dispatched.report('ACCEPTED', 1)
    assert dispatched.report('SUCCEEDED', 2)
    dispatched.now += 6.
    dispatched.receive()
    assert dispatched.a.get('A')['state'] == 'REVIEW'


def test_expiry_during_cancel_commit_cannot_forward_cancel(flow, monkeypatch):
    navigating(flow)
    # The pre-commit observation is timely. The send callback is too late.
    monkeypatch.setattr(no_load_bridge, 'monotonic', iter([39., 40.]).__next__)
    with pytest.raises(NavigationError, match='result_unknown'):
        flow.a.cancel('A')
    assert flow.a.get('A')['state'] == 'REVIEW'
    assert not flow.cancel.messages


def test_timely_cancel_has_its_own_deadline(flow):
    navigating(flow)
    flow.now += 29.
    assert flow.a.cancel('A')['state'] == 'CANCELING'
    flow.now += 5.
    flow.poll()
    assert flow.a.get('A')['state'] == 'CANCELING'
    flow.now += 1.
    flow.poll()
    assert flow.a.get('A')['state'] == 'REVIEW'
    assert len(flow.cancel.messages) == 1


def test_manual_recovery_after_http_expiry_gives_next_command_a_fresh_deadline(flow):
    navigating(flow)
    flow.now += 30.
    assert flow.a.get('A')['state'] == 'REVIEW'
    assert flow.a.confirm_idle('A', approved=True, no_active_goal=True, no_pending_dispatch=True)
    flow.dispatch.reply = Future()
    assert submit(flow.a, 'B')['state'] == 'ACCEPTED'
    flow.poll()
    flow.receive()
    navigating(flow)
    assert not flow.report('SUCCEEDED', 2, flow.first)
    flow.now += 29.
    assert flow.report('SUCCEEDED', 2)
    assert flow.a.get('B')['state'] == 'ARRIVED'
    assert flow.a.get('A')['state'] == 'CLOSED_UNCONFIRMED'
    assert len(flow.dispatch.messages) == 2


@pytest.mark.parametrize('seconds', [0., -1., float('nan'), float('inf')])
def test_result_timeout_must_be_positive_and_finite(tmp_path, monkeypatch, seconds):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    with pytest.raises(ValueError):
        no_load_bridge.NoLoadBridge(Mock(), tmp_path / 'a.db', Mock(), MAP,
                                    result_timeout=seconds)

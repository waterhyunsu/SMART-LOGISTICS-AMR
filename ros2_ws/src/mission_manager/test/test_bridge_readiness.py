"""No ROS graph. Drive A's timer and D's report callback in adversarial orders."""
from contextlib import closing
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
def flow(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    f = SimpleNamespace(approved=True, now=10., cancel=Client())
    monkeypatch.setattr(no_load_bridge, 'monotonic', lambda: f.now)
    node = Mock()
    f.endpoints = [SimpleNamespace(endpoint_gid=b'a'*16)]
    node.get_publishers_info_by_topic.return_value = f.endpoints
    clients = {DispatchGoal: Client(), LookupGoal: Client(), CancelGoal: f.cancel}
    node.create_client.side_effect = lambda srv, name: clients[srv]

    def sample():
        return Conditions(stamp=monotonic(), pose=(0, 0, 0), hardware=True, navigation=True,
                          approved=f.approved, stopped=True)

    with closing(no_load_bridge.NoLoadBridge(node, tmp_path / 'a.db', sample, MAP,
                                            timeout=6.)) as bridge:
        f.a, f.poll = bridge.commands, bridge._poll
        submit(f.a)
        f.poll()
        exchange = bridge._exchange
        clients[DispatchGoal].reply.set_result(receipt(exchange))
        f.poll()

        def report(name, seq):
            return bridge._report(event(exchange, name, seq), ReportGoalEvent.Response()).handled

        f.report = report
        yield f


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

from unittest.mock import Mock
from uuid import uuid4

import pytest
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
import verify_airport


@pytest.mark.parametrize("active_node", ["collision_monitor", "controller_server", None])
def test_lifecycle_shutdown_checks_both_nodes_after_manager_success(monkeypatch, active_node):
    trial = uuid4().hex
    node = Mock()
    manager = Mock()
    node.create_client.side_effect = [manager, Mock(), Mock()]
    node.count_services.return_value = 1
    names = ("collision_monitor", "controller_server")
    replies = [GetState.Response(current_state=State(
        id=State.PRIMARY_STATE_ACTIVE if name == active_node else State.PRIMARY_STATE_FINALIZED))
        for name in names]
    monkeypatch.setattr(verify_airport, "result", Mock(side_effect=[
        ManageLifecycleNodes.Response(success=True), *replies]))
    if active_node:
        with pytest.raises(RuntimeError, match=active_node):
            verify_airport.shutdown_navigation(node, trial)
    else:
        verify_airport.shutdown_navigation(node, trial)
        assert [call.args for call in node.create_client.call_args_list] == [
            (ManageLifecycleNodes, verify_airport.shutdown_service(trial)),
            *((GetState, f"/{name}/get_state") for name in names)]
    assert manager.call_async.call_args.args[0].command == ManageLifecycleNodes.Request.SHUTDOWN


def test_ambiguous_monitor_cannot_confirm_shutdown(monkeypatch):
    node = Mock()
    node.count_services.return_value = 2
    manager, monitor = Mock(), Mock()
    node.create_client.side_effect = [manager, monitor]
    monkeypatch.setattr(verify_airport, "result", Mock(return_value=ManageLifecycleNodes.Response(success=True)))
    with pytest.raises(RuntimeError, match="Ambiguous collision_monitor"):
        verify_airport.shutdown_navigation(node, uuid4().hex)
    monitor.call_async.assert_not_called()


def test_manager_refusal_fails_without_another_shutdown_request(monkeypatch):
    node = Mock()
    manager = node.create_client.return_value
    monkeypatch.setattr(verify_airport, "result", Mock(return_value=ManageLifecycleNodes.Response(success=False)))
    with pytest.raises(RuntimeError, match="Nav2 shutdown failed"):
        verify_airport.shutdown_navigation(node, uuid4().hex)
    manager.call_async.assert_called_once()
    node.create_client.assert_called_once()


@pytest.mark.parametrize("replies, expected_calls, ready", [
    (["timeout", "active"], [10, 10], True),
    (["timeout", "timeout", "timeout"], [10, 10, 1], False),
    (["late_active"], [10], False),
])
def test_startup_state_reads_share_a_deadline(monkeypatch, replies, expected_calls, ready):
    clock = [0.0]
    node = Mock()
    client = node.create_client.return_value
    futures = [Mock() for _ in replies]
    client.call_async.side_effect = futures
    timeouts = []

    def answer(_, future, timeout=10):
        reply = replies[len(timeouts)]
        timeouts.append(timeout)
        if reply == "timeout":
            clock[0] += timeout
            raise TimeoutError("ROS request timed out")
        if reply == "late_active":
            clock[0] = 21.01
        return GetState.Response(current_state=State(id=State.PRIMARY_STATE_ACTIVE))

    monkeypatch.setattr(verify_airport, "STARTUP_TIMEOUT", 21)
    monkeypatch.setattr(verify_airport, "monotonic", lambda: clock[0])
    monkeypatch.setattr(verify_airport, "result", answer)
    if ready:
        verify_airport.active(node, ("amcl",))
    else:
        with pytest.raises(TimeoutError, match="amcl"):
            verify_airport.active(node, ("amcl",))
    assert timeouts == expected_calls
    assert [call.args[0] for call in client.remove_pending_request.call_args_list] == [
        f for f, reply in zip(futures, replies) if reply == "timeout"]
    node.destroy_client.assert_called_once_with(client)


def test_readable_inactive_map_is_reported_if_later_reads_time_out(monkeypatch):
    clock = [0.0]
    reads = iter([GetState.Response(current_state=State(
        id=State.PRIMARY_STATE_INACTIVE, label="inactive")), TimeoutError()])

    def advance(seconds):
        clock[0] += seconds

    def read(_, __, timeout):
        reply = next(reads)
        if isinstance(reply, TimeoutError):
            advance(timeout)
            raise reply
        return reply

    monkeypatch.setattr(verify_airport, "monotonic", lambda: clock[0])
    monkeypatch.setattr(verify_airport, "sleep", advance)
    monkeypatch.setattr(verify_airport, "STARTUP_TIMEOUT", 2)
    monkeypatch.setattr(verify_airport, "result", read)
    node = Mock()
    with pytest.raises(TimeoutError, match="map_server.*last observed: inactive"):
        verify_airport.active(node, ("map_server", "amcl"))
    node.create_client.assert_called_once_with(GetState, "/map_server/get_state")


def test_unanswered_shutdown_reports_component_states_without_resending(monkeypatch):
    node = Mock()
    manager = Mock()
    node.create_client.side_effect = [manager, Mock(), Mock()]
    node.count_services.return_value = 1
    monkeypatch.setattr(verify_airport, "result", Mock(side_effect=[
        TimeoutError("ROS request timed out"), TimeoutError("ROS request timed out"),
        GetState.Response(current_state=State(id=State.PRIMARY_STATE_FINALIZED, label="finalized")),
    ]))
    with pytest.raises(TimeoutError, match="collision_monitor=unconfirmed.*controller_server=finalized"):
        verify_airport.shutdown_navigation(node, uuid4().hex)
    manager.call_async.assert_called_once()

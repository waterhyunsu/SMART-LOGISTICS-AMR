from unittest.mock import Mock
from uuid import uuid4

import pytest
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
import verify_airport


@pytest.mark.parametrize("state_id", [State.PRIMARY_STATE_ACTIVE, State.PRIMARY_STATE_FINALIZED])
def test_lifecycle_shutdown_checks_monitor_even_after_manager_success(monkeypatch, state_id):
    trial = uuid4().hex
    node = Mock()
    manager, monitor = Mock(), Mock()
    node.create_client.side_effect = [manager, monitor]
    node.count_services.return_value = 1
    monkeypatch.setattr(verify_airport, "result", Mock(side_effect=[
        ManageLifecycleNodes.Response(success=True),
        GetState.Response(current_state=State(id=state_id))]))
    if state_id == State.PRIMARY_STATE_FINALIZED:
        verify_airport.shutdown_navigation(node, trial)
    else:
        with pytest.raises(RuntimeError, match="collision_monitor"):
            verify_airport.shutdown_navigation(node, trial)
    assert node.create_client.call_args_list[0].args == (ManageLifecycleNodes, verify_airport.shutdown_service(trial))
    assert node.create_client.call_args_list[1].args == (GetState, "/collision_monitor/get_state")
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

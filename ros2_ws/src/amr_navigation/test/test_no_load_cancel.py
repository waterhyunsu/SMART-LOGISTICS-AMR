"""Exercise the opt-in no-load cancel service without starting a ROS graph."""
import asyncio
from dataclasses import replace
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from unique_identifier_msgs.msg import UUID

from amr_navigation import gate1_mock as gate
from amr_navigation.no_load_cancel import CancelableDispatcher


GID = '12' * 16
OTHER = '34' * 16
CONTEXT = gate.GoalContext('navigation-c1', 'c1', 1, 'A', '56' * 16, GID)


def goal_info(gid=GID):
    return GoalInfo(goal_id=UUID(uuid=list(bytes.fromhex(gid))))


def accepted(gid=GID):
    return CancelGoal.Response(goals_canceling=[goal_info(gid)])


@pytest.fixture
def setup_dispatcher(monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    monkeypatch.setattr(gate, 'ActionClient', Mock())

    def setup(context=CONTEXT, gid=GID):
        node = Mock(contexts={gid: context}, attempts={context.attempt_id: gid})
        idle = Mock(return_value=True)
        disp = CancelableDispatcher(node, gate.MOCK_WAYPOINTS, controller_idle=idle)
        action = Mock(accepted=True, goal_id=goal_info(gid).goal_id)
        action.cancel_goal_async.return_value = Future()
        ticket = gate.SimpleTicket(context, gid)
        disp.records[gid] = gate.DispatchRecord(ticket, 'ACTIVE', 1.0, action)
        service = node.create_service.call_args
        assert service.args[:2] == (CancelGoal, 'cancel_navigation_goal')
        assert isinstance(service.kwargs['callback_group'], ReentrantCallbackGroup)
        return disp, service.args[2], action, idle

    return setup


def cancel(service, info=None):
    request = CancelGoal.Request(goal_info=info or goal_info())
    return asyncio.run(service(request, CancelGoal.Response()))


@pytest.mark.parametrize('context', [CONTEXT, replace(CONTEXT, waypoint_id='HOME', step_id='')])
def test_exact_cancel_once_then_only_confirm_matching_terminal_and_idle(setup_dispatcher, context):
    disp, service, action, idle = setup_dispatcher(context)
    action.cancel_goal_async.return_value.set_result(accepted())
    for _ in range(2):
        assert cancel(service) == accepted()
    action.cancel_goal_async.assert_called_once_with()
    assert not disp.confirmed_stop(GID)
    idle.assert_not_called()
    disp._terminal(GID, 'CANCELED', '')
    assert disp.inspect(GID)[:2] == (gate.NavigationObservation.NO_ACTIVE_GOAL, True)
    idle.assert_called_once_with(GID)
    disp.records[OTHER] = gate.DispatchRecord(None, 'SENT', 2.0)
    assert disp.inspect(GID)[:2] == (gate.NavigationObservation.UNKNOWN, False)


@pytest.mark.parametrize('gid,sec,nsec', [
    ('00' * 16, 0, 0), (OTHER, 0, 0), (GID, 1, 0), (GID, 0, 1),
])
def test_cannot_cancel_all_by_time_or_another_uuid(setup_dispatcher, gid, sec, nsec):
    # Even if a bad dispatch previously stored an all-zero UUID, never forward it.
    stored = GID if gid == OTHER else gid
    _, service, action, _ = setup_dispatcher(replace(CONTEXT, nav_goal_id=stored), stored)
    info = goal_info(gid)
    info.stamp.sec, info.stamp.nanosec = sec, nsec
    reply = cancel(service, info)
    assert reply.return_code != reply.ERROR_NONE and not reply.goals_canceling
    action.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('context', [
    replace(CONTEXT, mission_id='logistics-c1'),
    replace(CONTEXT, mission_id='navigation-', step_id='', waypoint_id='HOME'),
    replace(CONTEXT, mission_id='navigation-wrong'),
    replace(CONTEXT, waypoint_id='HOME'),
    replace(CONTEXT, plan_version=2),
    replace(CONTEXT, nav_goal_id=OTHER),
])
def test_cannot_cancel_logistics_or_unrelated_goal(setup_dispatcher, context):
    _, service, action, _ = setup_dispatcher(context)
    assert cancel(service).return_code != CancelGoal.Response.ERROR_NONE
    action.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('mismatch', ['state', 'context', 'attempt', 'handle', 'uuid', 'accepted'])
def test_requires_original_active_accepted_handle(setup_dispatcher, mismatch):
    disp, service, action, _ = setup_dispatcher()
    if mismatch == 'state':
        disp.records[GID].state = 'SENT'
    elif mismatch == 'context':
        disp.node.contexts[GID] = replace(CONTEXT, waypoint_id='B')
    elif mismatch == 'attempt':
        disp.node.attempts[CONTEXT.attempt_id] = OTHER
    elif mismatch == 'handle':
        disp.records[GID].goal_handle = None
    elif mismatch == 'uuid':
        action.goal_id = goal_info(OTHER).goal_id
    else:
        action.accepted = False
    assert cancel(service).return_code != CancelGoal.Response.ERROR_NONE
    action.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('response', [
    None, accepted(OTHER), CancelGoal.Response(), CancelGoal.Response(
        return_code=CancelGoal.Response.ERROR_REJECTED, goals_canceling=[goal_info()]),
    CancelGoal.Response(goals_canceling=[goal_info(), goal_info(OTHER)]),
    RuntimeError('await failed'), 'send failed',
])
def test_missing_or_malformed_ack_keeps_slot_blocked(setup_dispatcher, response):
    disp, service, action, _ = setup_dispatcher()
    future = action.cancel_goal_async.return_value
    if response == 'send failed':
        action.cancel_goal_async.side_effect = RuntimeError(response)
    elif isinstance(response, Exception):
        future.set_exception(response)
    else:
        future.set_result(response)
    for _ in range(2):
        reply = cancel(service)
        assert reply.return_code == reply.ERROR_UNKNOWN_GOAL_ID and not reply.goals_canceling
    action.cancel_goal_async.assert_called_once_with()
    disp._terminal(GID, 'CANCELED', '')
    assert disp.inspect(GID)[:2] == (gate.NavigationObservation.UNKNOWN, False)


def test_terminal_before_ack_does_not_release_slot(setup_dispatcher):
    disp, service, action, _ = setup_dispatcher()
    requests = [service(CancelGoal.Request(goal_info=goal_info()), CancelGoal.Response())
                for _ in range(2)]
    for pending in requests:
        assert pending.send(None) is action.cancel_goal_async.return_value
    action.cancel_goal_async.assert_called_once_with()
    disp._terminal(GID, 'CANCELED', '')
    assert not disp.confirmed_stop(GID)
    action.cancel_goal_async.return_value.set_result(accepted())
    for pending in requests:
        with pytest.raises(StopIteration) as done:
            pending.send(None)
        assert done.value.value == accepted()
    assert disp.confirmed_stop(GID)


@pytest.mark.parametrize('terminal,error,proof', [
    ('ABORTED', 0, True), ('CANCELED', 1, True), ('CANCELED', 0, 1),
    ('CANCELED', 0, False), ('CANCELED', 0, None), ('CANCELED', 0, RuntimeError()),
])
def test_unverified_stop_remains_unknown(setup_dispatcher, terminal, error, proof):
    disp, service, action, idle = setup_dispatcher()
    action.cancel_goal_async.return_value.set_result(accepted())
    assert cancel(service) == accepted()
    disp._terminal(GID, terminal, '', error)
    idle.side_effect = [proof, proof]
    assert disp.inspect(GID)[:2] == (gate.NavigationObservation.UNKNOWN, False)
    assert disp.has_pending()


@pytest.mark.parametrize('key,value', [
    ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET'),
    ('ROS_STATIC_PEERS', 'peer'),
    ('ROS_DISCOVERY_SERVER', 'server'),
    ('ROS_LOCALHOST_ONLY', '1'),
])
def test_nonisolated_d_never_registers_cancel(monkeypatch, key, value):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    monkeypatch.setenv(key, value)
    node = Mock()
    with pytest.raises(RuntimeError, match='isolated'):
        CancelableDispatcher(node, gate.MOCK_WAYPOINTS, controller_idle=Mock())
    node.create_service.assert_not_called()


def test_missing_idle_provider_does_not_advertise_cancel():
    node = Mock()
    with pytest.raises(TypeError):
        CancelableDispatcher(node, gate.MOCK_WAYPOINTS, controller_idle=None)
    node.create_service.assert_not_called()


@pytest.mark.parametrize('code', [CancelGoal.Response.ERROR_GOAL_TERMINATED,
                                  CancelGoal.Response.ERROR_REJECTED])
def test_only_explicit_clean_refusal_can_race_success(setup_dispatcher, code):
    _, service, action, _ = setup_dispatcher()
    ack = CancelGoal.Response(return_code=code)
    action.cancel_goal_async.return_value.set_result(ack)
    assert cancel(service) == ack


def test_success_before_request_returns_terminal_for_matching_uuid_only(setup_dispatcher):
    disp, service, action, _ = setup_dispatcher()
    disp._terminal(GID, 'SUCCEEDED', '')
    assert cancel(service).return_code == CancelGoal.Response.ERROR_GOAL_TERMINATED
    unknown = cancel(service, goal_info(OTHER))
    assert unknown.return_code == unknown.ERROR_UNKNOWN_GOAL_ID
    action.cancel_goal_async.assert_not_called()

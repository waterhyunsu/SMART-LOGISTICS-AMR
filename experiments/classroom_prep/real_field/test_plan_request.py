"""Jazzy messages and fake action futures. No ROS context, graph or robot."""
from concurrent.futures import Future
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from .destinations import Proposal
from .field_inputs import read_action_path
from .plan_request import ACTION, PlanRequest, PlannedPath
from .test_field_inputs import GID, MS, STEADY, WALL, path, stamped


action = pytest.importorskip('rclpy.action')
Compute = pytest.importorskip('nav2_msgs.action').ComputePathToPose
Status = pytest.importorskip('action_msgs.msg').GoalStatus
UUID = pytest.importorskip('unique_identifier_msgs.msg').UUID
PROPOSAL = Proposal('req1', 'S1', 'map_a')
TARGET = (.85, 0., .6)


@pytest.fixture
def rig(monkeypatch):
    r = SimpleNamespace(node=Mock(), clock=10., accept=Future(), result=Future())
    r.node.get_parameter.return_value.value = False
    r.node.get_clock.return_value.ros_time_is_active = False
    now = r.node.get_clock.return_value.now.return_value
    now.to_msg.return_value = stamped(path(), 50).header.stamp
    now.nanoseconds = WALL
    r.node.count_publishers.return_value = 0
    r.node.count_services.return_value = 1
    r.node.resolve_topic_name.return_value = '/test' + ACTION
    r.pub = SimpleNamespace(endpoint_gid=list(GID))
    r.node.get_publishers_info_by_topic.return_value = [r.pub]
    factory = Mock()
    monkeypatch.setattr(action, 'ActionClient', factory)
    r.client = factory.return_value
    r.client.server_is_ready.return_value = True
    r.client.send_goal_async.return_value = r.accept
    r.handle = Mock(accepted=True)
    r.handle.get_result_async.return_value = r.result
    r.reply = Compute.Impl.GetResultService.Response(status=Status.STATUS_SUCCEEDED)
    r.reply.result.path = path()
    r.plan = PlanRequest(r.node, GID, clock=lambda: r.clock)
    factory.assert_called_once_with(r.node, Compute, ACTION)
    key = r.plan.begin(PROPOSAL, TARGET)
    r.handle.goal_id = UUID(uuid=list(bytes.fromhex(key)))
    return r


def test_only_local_single_leg_and_one_consumption(rig):
    r = rig
    assert r.plan.poll() is None
    with pytest.raises(RuntimeError):
        r.plan.begin(PROPOSAL, TARGET)
    (goal,), kw = r.client.send_goal_async.call_args
    assert kw['goal_uuid'] == r.handle.goal_id
    assert not goal.use_start and goal.planner_id == 'GridBased'
    assert goal.goal.header.frame_id == 'map' and goal.goal.pose.position.x == TARGET[0]
    for part in ('send_goal', 'get_result', 'cancel_goal'):
        r.node.count_services.assert_any_call('/test' + ACTION + '/_action/' + part)
    r.accept.set_result(r.handle)
    assert r.plan.poll() is None
    r.result.set_result(r.reply)
    plan = r.plan.poll()
    assert plan == PlannedPath(PROPOSAL, r.reply.result.path)
    assert read_action_path(plan.path, WALL, STEADY)[1] == 9.97
    assert r.plan.poll() is None
    r.handle.get_result_async.assert_called_once()
    with pytest.raises(ValueError):
        r.plan.begin(replace(PROPOSAL, waypoint_id='G1'), TARGET)
    r.client.send_goal_async.return_value = Future()
    key = r.plan.begin(replace(PROPOSAL, command_id='req2'), TARGET)
    assert bytes(r.handle.goal_id.uuid).hex() != key
    r.plan.abort()
    r.handle.cancel_goal_async.assert_not_called()


def test_retire_completed_plan_releases_client_once(rig):
    rig.accept.set_result(rig.handle)
    rig.result.set_result(rig.reply)
    assert rig.plan.poll() == PlannedPath(PROPOSAL, rig.reply.result.path)
    rig.plan.abort()
    rig.plan.abort()
    rig.client.destroy.assert_called_once_with()
    rig.handle.cancel_goal_async.assert_not_called()


def test_planner_identity_and_no_sim_checked_before_send(rig):
    rig.plan.abort()
    with pytest.raises(ValueError):
        PlanRequest(rig.node, bytes(16))
    rig.node.get_clock.return_value.ros_time_is_active = True
    second = PlanRequest(rig.node, GID)
    with pytest.raises(RuntimeError):
        second.begin(PROPOSAL, TARGET)
    rig.client.send_goal_async.assert_called_once()


def test_one_recheck_only_for_previewed_proposal_and_existing_target(rig):
    r = rig
    r.accept.set_result(r.handle)
    r.result.set_result(r.reply)
    assert r.plan.poll()
    with pytest.raises(ValueError):
        r.plan.recheck(replace(PROPOSAL, command_id='other'))
    old = bytes(r.handle.goal_id.uuid).hex()
    key = r.plan.recheck(PROPOSAL)
    assert key != old
    assert r.client.send_goal_async.call_count == 2
    assert r.client.send_goal_async.call_args.args[0].goal.pose.position.x == TARGET[0]
    r.handle.goal_id = UUID(uuid=list(bytes.fromhex(key)))
    assert r.plan.poll()
    with pytest.raises(ValueError):
        r.plan.recheck(PROPOSAL)
    assert r.client.send_goal_async.call_count == 2


def test_late_mismatched_handle_never_cancels_other_goal(rig):
    rig.plan.abort()
    rig.handle.goal_id = UUID(uuid=[7]*16)
    rig.accept.set_result(rig.handle)
    rig.handle.cancel_goal_async.assert_not_called()
    assert rig.plan.poll() is None


@pytest.mark.parametrize('fault', ['clock', 'simulation', 'service', 'lost', 'duplicate',
                                   'changed', 'timeout', 'backwards', 'abort'])
def test_late_acceptance_cancels_only_once(rig, fault):
    r = rig
    if fault == 'clock':
        r.node.count_publishers.return_value = 1
    elif fault == 'simulation':
        r.node.get_parameter.return_value.value = True
    elif fault == 'service':
        r.node.count_services.return_value = 2
    elif fault == 'lost':
        r.client.server_is_ready.return_value = False
    elif fault == 'duplicate':
        r.node.get_publishers_info_by_topic.return_value = [r.pub, r.pub]
    elif fault == 'changed':
        r.pub.endpoint_gid = [7]*16
    elif fault == 'timeout':
        r.clock += 5.
    elif fault == 'backwards':
        r.clock -= .01
    if fault != 'abort':
        with pytest.raises(RuntimeError):
            r.plan.poll()
    r.plan.abort()
    r.client.destroy.assert_not_called()
    r.accept.set_result(r.handle)
    r.plan.abort()
    assert r.plan.poll() is None
    r.handle.cancel_goal_async.assert_called_once()
    r.handle.get_result_async.assert_not_called()
    with pytest.raises(RuntimeError):
        r.plan.begin(PROPOSAL, TARGET)
    r.client.send_goal_async.assert_called_once()


@pytest.mark.parametrize('fault', ['rejected', 'uuid', 'canceled', 'error', 'endpoint',
                                   'wrong_frame', 'earlier_path', 'expired', 'deadline'])
def test_ambiguous_or_unsuccessful_path_never_delivered(rig, fault):
    r = rig
    if fault == 'rejected':
        r.handle.accepted = False
    elif fault == 'uuid':
        r.handle.goal_id = UUID()
    elif fault == 'canceled':
        r.reply.status = Status.STATUS_CANCELED
    elif fault == 'error':
        r.reply.result.error_code = 1
    elif fault == 'endpoint':
        r.reply.result.path.poses[-1].pose.position.x = 1.2
    elif fault == 'wrong_frame':
        r.reply.result.path.poses[0].header.frame_id = 'odom'
    elif fault == 'earlier_path':
        stamped(r.reply.result.path, 60)
    elif fault == 'expired':
        r.node.get_clock.return_value.now.return_value.nanoseconds = WALL + 150*MS
    r.accept.set_result(r.handle)
    if fault == 'deadline':
        r.clock += 4.99
        assert r.plan.poll() is None
        r.clock = 15.
    r.result.set_result(r.reply)
    with pytest.raises(RuntimeError):
        r.plan.poll()
    assert r.plan.poll() is None
    if fault in ('rejected', 'uuid'):
        r.handle.cancel_goal_async.assert_not_called()
    else:
        r.handle.cancel_goal_async.assert_called_once()

"""Integration checks for the optional #35 + #36 airport dispatcher.

Run with the combined ROS workspace sourced, using pytest on this file explicitly.
"""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_navigation.gate1_mock import NavigationObservation
from owned_stop_dispatcher import OwnedStopDispatcher


@pytest.fixture
def dispatcher(tmp_path):
    disp = object.__new__(OwnedStopDispatcher)
    disp.node = Mock()
    disp.node.get_publishers_info_by_topic.return_value = [
        SimpleNamespace(node_name="airport_pose_observer", node_namespace="/")
    ]
    disp.directory = tmp_path
    writer = Mock()
    writer.get_publisher_count.return_value = 1
    disp.motion_status = [writer]
    disp.proofs = {}
    disp.pending_seals = set()
    disp.consumed = set()
    disp.cancels = {}
    disp.states = {}
    disp.records = {}
    disp.log = Mock()
    (tmp_path / "base.xml").write_text('<root><FollowPath server_timeout="100"/></root>')
    return disp


def test_unreadable_ledger_keeps_hold_and_still_requests_parent_stop(dispatcher):
    gid = "a" * 32
    handle = Mock()
    dispatcher.records[gid] = SimpleNamespace(state="ACTIVE", goal_handle=handle,
                                              terminal=None)
    assert dispatcher.cancel(gid)
    handle.cancel_goal_async.assert_called_once()
    assert not dispatcher.confirmed_stop(gid)


def test_seal_tracks_only_registered_children_and_preserves_tree_settings(dispatcher):
    gid, child = "a" * 32, "b" * 32
    tree = Path(dispatcher.behavior_tree_for(SimpleNamespace(nav_goal_id=gid)))
    xml = tree.read_text()
    assert 'MoveitOwnedFollow' in xml and gid in xml and 'server_timeout="100"' in xml
    (tree.parent / child).touch()
    dispatcher.states = {child: 2, "c" * 32: 2}
    dispatcher._seal(gid)
    assert (tree.parent / "closed").is_file()
    assert dispatcher.proofs[gid].cancel_targets() == {child}


def test_stationary_xy_with_rotating_body_keeps_hold(dispatcher):
    import math
    from nav_msgs.msg import Odometry
    from stop_evidence import StopEvidence
    from unittest.mock import patch

    dispatcher.records['parent'] = SimpleNamespace(terminal="CANCELED")
    proof = StopEvidence({'child'})
    proof.status({'child': 5})
    dispatcher.proofs['parent'] = proof
    msg = Odometry()
    msg.header.frame_id = "world"
    msg.child_frame_id = "base_footprint"
    for i in range(61):
        stamp = 1_000_000_000 + i * 36_000_000
        dispatcher.node.get_clock().now().nanoseconds = stamp
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        msg.pose.pose.orientation.w = math.cos(i * .004)
        msg.pose.pose.orientation.z = math.sin(i * .004)
        with patch("owned_stop_dispatcher.time.monotonic", return_value=i * .036):
            dispatcher._position(msg)
    assert not proof.confirmed(stamp, 2.16)


def test_consumed_proof_cannot_confirm_a_late_lookup(dispatcher):
    gid = 'a' * 32
    dispatcher.records[gid] = SimpleNamespace(state='DONE', terminal='CANCELED', detail='old cancel')
    dispatcher.consumed.add(gid)
    observation, no_pending, _ = dispatcher.inspect(gid)
    assert observation.name == 'UNKNOWN' and not no_pending
    assert not dispatcher.has_pending()


def test_matching_uuid_on_another_action_cannot_cancel_foreign_goal(dispatcher):
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from stop_evidence import StopEvidence
    from unique_identifier_msgs.msg import UUID

    child = 'b' * 32
    proof = StopEvidence({child})
    dispatcher.proofs['parent'] = proof
    item = GoalStatus()
    item.goal_info.goal_id = UUID(uuid=list(bytes.fromhex(child)))
    item.status = GoalStatus.STATUS_SUCCEEDED
    dispatcher._status("follow_path", GoalStatusArray(status_list=[item]))
    item.status = GoalStatus.STATUS_EXECUTING
    dispatcher._status("spin", GoalStatusArray(status_list=[item]))
    assert not proof.quiet
    assert proof.cancel_targets() == set()
    item.status = GoalStatus.STATUS_CANCELED
    dispatcher._status("spin", GoalStatusArray(status_list=[item]))
    assert proof.quiet


def test_missing_motion_status_writer_invalidates_previous_window(dispatcher):
    from nav_msgs.msg import Odometry
    from stop_evidence import StopEvidence

    gid = 'parent'
    dispatcher.records[gid] = SimpleNamespace(terminal="ABORTED")
    proof = StopEvidence({'child'})
    proof.status({'child': 6})
    dispatcher.proofs[gid] = proof
    for i in range(61):
        proof.position(1_000_000_000 + i * 36_000_000, (0., 0., 0.), i * .036, 1_000_000_000 + i * 36_000_000)
    assert proof.confirmed(3_160_000_000, 2.16)
    writer = Mock()
    writer.get_publisher_count.return_value = 0
    dispatcher.motion_status = [writer]
    msg = Odometry()
    msg.header.frame_id = "world"
    msg.child_frame_id = "base_footprint"
    msg.header.stamp.sec, msg.header.stamp.nanosec = 3, 196000000
    dispatcher._position(msg)
    assert not proof.samples


@pytest.mark.parametrize(("frame", "base", "writers", "expected"), [
    ("world", "base_footprint", ["airport_pose_observer"], True),
    ("odom", "base_footprint", ["airport_pose_observer"], False),
    ("world", "other_robot", ["airport_pose_observer"], False),
    ("world", "base_footprint", ["airport_pose_observer", "other_observer"], False),
    ("world", "base_footprint", ["other_observer"], False),
])
def test_release_needs_world_pose_from_one_airport_observer(dispatcher, frame, base, writers, expected):
    from nav_msgs.msg import Odometry
    from stop_evidence import StopEvidence

    dispatcher.node = Mock()
    dispatcher.node.get_publishers_info_by_topic.return_value = [
        SimpleNamespace(node_name=name, node_namespace="/") for name in writers
    ]
    dispatcher.records["parent"] = SimpleNamespace(terminal="CANCELED")
    evidence = StopEvidence({"child"})
    evidence.status({"child": 5})
    dispatcher.proofs["parent"] = evidence
    msg = Odometry()
    msg.pose.pose.orientation.w = 1.
    msg.header.frame_id, msg.child_frame_id = frame, base
    for i in range(61):
        stamp = 1_000_000_000 + i * 36_000_000
        dispatcher.node.get_clock().now().nanoseconds = stamp
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        dispatcher._position(msg)
    assert evidence.confirmed(stamp, evidence.received or 0.) is expected


def test_busy_follow_sender_does_not_delay_parent_cancel(dispatcher):
    import fcntl
    import threading

    parent = "a" * 32
    child = "b" * 32
    tree = Path(dispatcher.behavior_tree_for(SimpleNamespace(nav_goal_id=parent)))
    handle = Mock()
    dispatcher.records[parent] = SimpleNamespace(state="ACTIVE", goal_handle=handle, terminal=None)
    dispatcher.cancel_clients = {}
    entered, release = threading.Event(), threading.Event()

    def sender():
        with (tree.parent / "lock").open() as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            entered.set()
            release.wait(timeout=2)
            (tree.parent / child).touch()

    worker = threading.Thread(target=sender)
    worker.start()
    try:
        assert entered.wait(2)
        assert dispatcher.cancel(parent)
        handle.cancel_goal_async.assert_called_once()
        assert worker.is_alive(), "parent cancellation waited for the FollowPath writer"
        assert (tree.parent / "closed").exists()
        assert parent not in dispatcher.proofs
    finally:
        release.set()
        worker.join(timeout=3)
    dispatcher._cancel_children()
    assert dispatcher.proofs[parent].children == {child}


def test_lost_cancel_retries_only_the_unfinished_owned_uuid(dispatcher, monkeypatch):
    from rclpy.task import Future
    from stop_evidence import StopEvidence

    child, foreign = "b" * 32, "c" * 32
    proof = StopEvidence({child})
    proof.status({child: 2, foreign: 2})
    dispatcher.proofs["parent"] = proof
    dispatcher.cancels = {}
    client = Mock()
    dispatcher.cancel_clients = {"follow_path": client}
    first, second = Future(), Future()
    client.call_async.side_effect = [first, second]
    clock = [10.]
    monkeypatch.setattr("owned_stop_dispatcher.time.monotonic", lambda: clock[0])
    dispatcher._cancel_children()
    clock[0] += .5
    dispatcher._cancel_children()
    assert client.call_async.call_count == 1
    clock[0] += .51
    dispatcher._cancel_children()
    assert client.call_async.call_count == 2
    client.remove_pending_request.assert_called_once_with(first)
    assert all(bytes(call.args[0].goal_info.goal_id.uuid).hex() == child
               for call in client.call_async.call_args_list)
    proof.status({child: 5})
    clock[0] += 2.
    dispatcher._cancel_children()
    assert client.call_async.call_count == 2 and not dispatcher.cancels
    assert not proof.quiet  # Foreign action still active.


@pytest.mark.parametrize(("tag", "action"), [("Spin", "spin"), ("BackUp", "backup")])
def test_unacknowledged_recovery_child_keeps_parent_pending(dispatcher, tag, action):
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from rclpy.task import Future

    parent, follow, child = "a" * 32, "b" * 32, "c" * 32
    (dispatcher.directory / "base.xml").write_text(
        f'<root><FollowPath/><{tag} server_timeout="100"/></root>')
    tree = Path(dispatcher.behavior_tree_for(SimpleNamespace(nav_goal_id=parent)))
    assert f'MoveitOwned{tag}' in tree.read_text()
    (tree.parent / follow).touch()
    (tree.parent / f"{action}.{child}").touch()
    dispatcher.states[follow] = 4
    dispatcher._seal(parent)
    assert not dispatcher.proofs[parent].quiet
    item = GoalStatus()
    item.goal_info.goal_id.uuid = list(bytes.fromhex(child))
    item.status = GoalStatus.STATUS_EXECUTING
    dispatcher._status(action, GoalStatusArray(status_list=[item]))
    client = Mock()
    client.call_async.return_value = Future()
    dispatcher.cancel_clients = {action: client, "follow_path": Mock()}
    dispatcher._cancel_children()
    client.call_async.assert_called_once()
    assert bytes(client.call_async.call_args.args[0].goal_info.goal_id.uuid).hex() == child
    dispatcher.cancel_clients["follow_path"].call_async.assert_not_called()
    item.status = GoalStatus.STATUS_CANCELED
    dispatcher._status(action, GoalStatusArray(status_list=[item]))
    assert dispatcher.proofs[parent].quiet


def test_frozen_sim_clock_keeps_controller_cancel_timer_running(tmp_path, monkeypatch):
    import time
    from uuid import uuid4

    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from owned_stop_dispatcher import Nav2Dispatcher
    from stop_evidence import StopEvidence

    monkeypatch.setenv("MOVEIT_SIM_LEDGER", str(tmp_path))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "OFF")
    ctx = Context()
    ctx.init(domain_id=82)
    token = uuid4().hex
    node = rclpy.create_node("paused_clock_" + token, context=ctx,
                             cli_args=["--ros-args", "-r", f"/clock:=/unused_{token}"],
                             parameter_overrides=[Parameter("use_sim_time", value=True)])
    executor = SingleThreadedExecutor(context=ctx)
    try:
        executor.add_node(node)
        # Exercise the real Jazzy timer; all motion subscriptions and clients are inert.
        facade = Mock()
        facade.create_timer = node.create_timer
        monkeypatch.setattr(Nav2Dispatcher, "__init__", lambda self: setattr(self, "node", facade))
        disp = OwnedStopDispatcher()
        child = "b" * 32
        proof = StopEvidence({child})
        proof.status({child: 2})
        disp.proofs["parent"] = proof
        client = disp.cancel_clients["follow_path"]
        end = time.monotonic() + 1.
        while not client.call_async.called and time.monotonic() < end:
            executor.spin_once(timeout_sec=.05)
        assert node.get_clock().now().nanoseconds == 0
        client.call_async.assert_called_once()
        assert bytes(client.call_async.call_args.args[0].goal_info.goal_id.uuid).hex() == child
        assert not proof.quiet
    finally:
        executor.shutdown()
        node.destroy_node()
        ctx.try_shutdown()


def test_queued_world_positions_from_before_terminal_cannot_confirm_stop(dispatcher):
    from nav_msgs.msg import Odometry
    from stop_evidence import StopEvidence

    parent = "parent"
    dispatcher.records[parent] = SimpleNamespace(terminal="ABORTED")
    proof = StopEvidence({"child"})
    dispatcher.proofs[parent] = proof
    proof.status({"child": 6})
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = "world", "base_footprint"
    msg.pose.pose.orientation.w = 1.

    def deliver(stamp, now):
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        dispatcher.node.get_clock().now().nanoseconds = now
        dispatcher._position(msg)

    terminal_time = 3_160_000_000
    for i in range(61):
        deliver(1_000_000_000 + i * 36_000_000, terminal_time)
    assert not dispatcher.confirmed_stop(parent)
    for i in range(1, 61):
        now = terminal_time + i * 36_000_000
        deliver(now, now)
    assert dispatcher.confirmed_stop(parent)


def test_late_follow_is_canceled_after_transient_ledger_read_failure(dispatcher, monkeypatch):
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from motion_ownership import reserved_motion

    gid, first, late = "a" * 32, "b" * 32, "c" * 32
    tree = Path(dispatcher.behavior_tree_for(SimpleNamespace(nav_goal_id=gid)))
    (tree.parent / first).touch()
    (tree.parent / late).touch()
    dispatcher.records[gid] = SimpleNamespace(state="ACTIVE", terminal=None, late=False, ticket=Mock())
    dispatcher.on_event = Mock()
    dispatcher.states[first] = GoalStatus.STATUS_SUCCEEDED
    client = Mock()
    dispatcher.cancel_clients = {"follow_path": client}
    read = Mock(side_effect=OSError("temporary ledger read failure"))
    monkeypatch.setattr("owned_stop_dispatcher.reserved_motion", read)
    dispatcher._terminal(gid, "ABORTED", "controller stop unconfirmed")
    assert (tree.parent / "closed").is_file()
    assert dispatcher.inspect(gid)[:2] == (NavigationObservation.UNKNOWN, False)

    item = GoalStatus()
    item.goal_info.goal_id.uuid = list(bytes.fromhex(late))
    item.status = GoalStatus.STATUS_EXECUTING
    dispatcher._status("follow_path", GoalStatusArray(status_list=[item]))
    dispatcher._cancel_children()
    client.call_async.assert_not_called()
    assert dispatcher.has_pending()
    dispatcher.log.error.assert_called_once()
    monkeypatch.setattr("owned_stop_dispatcher.reserved_motion", reserved_motion)
    dispatcher._cancel_children()
    client.call_async.assert_called_once()
    assert bytes(client.call_async.call_args.args[0].goal_info.goal_id.uuid).hex() == late
    assert dispatcher.has_pending()
    assert gid not in dispatcher.pending_seals
    dispatcher.on_event.assert_called_once()


@pytest.mark.parametrize("missing", ["motion", "observer"])
def test_lookup_writer_loss_requires_new_stationary_window(dispatcher, monkeypatch, missing):
    from stop_evidence import StopEvidence

    gid = "a" * 32
    dispatcher.records[gid] = SimpleNamespace(state="DONE", terminal="ABORTED", detail="timeout")
    proof = StopEvidence({"child"})
    proof.status({"child": 5})
    dispatcher.proofs[gid] = proof
    for i in range(61):
        stamp = 1_000_000_000 + i * 36_000_000
        proof.position(stamp, (0., 0., 0.), i * .036, stamp)
    dispatcher.node.get_clock().now().nanoseconds = stamp
    monkeypatch.setattr("owned_stop_dispatcher.time.monotonic", lambda: 2.16)
    assert dispatcher.inspect(gid)[:2] == (NavigationObservation.NO_ACTIVE_GOAL, True)
    source = (dispatcher.motion_status[0].get_publisher_count if missing == "motion"
              else dispatcher.node.get_publishers_info_by_topic)
    previous = source.return_value
    source.return_value = 0 if missing == "motion" else []
    assert dispatcher.inspect(gid)[:2] == (NavigationObservation.UNKNOWN, False)
    source.return_value = previous
    assert dispatcher.inspect(gid)[:2] == (NavigationObservation.UNKNOWN, False)
    assert dispatcher.has_pending()
    for i in range(1, 62):
        stamp = 3_160_000_000 + i * 36_000_000
        proof.position(stamp, (0., 0., 0.), 2.16 + i * .036, stamp)
    dispatcher.node.get_clock().now().nanoseconds = stamp
    monkeypatch.setattr("owned_stop_dispatcher.time.monotonic", lambda: 2.16 + 61 * .036)
    assert dispatcher.inspect(gid)[:2] == (NavigationObservation.NO_ACTIVE_GOAL, True)

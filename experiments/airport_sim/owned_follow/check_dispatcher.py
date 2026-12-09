"""Integration checks for the optional #35 + #36 airport dispatcher.

Run with the combined ROS workspace sourced, using pytest on this file explicitly.
"""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from owned_stop_dispatcher import OwnedStopDispatcher


@pytest.fixture
def dispatcher(tmp_path):
    disp = object.__new__(OwnedStopDispatcher)
    disp.directory = tmp_path
    disp.proofs = {}
    disp.consumed = set()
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
    for i in range(61):
        stamp = 1_000_000_000 + i * 36_000_000
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        msg.pose.pose.orientation.w = math.cos(i * .004)
        msg.pose.pose.orientation.z = math.sin(i * .004)
        with patch("owned_stop_dispatcher.time.monotonic", return_value=i * .036):
            dispatcher._position(msg)
    assert not proof.confirmed(stamp, 2.16)

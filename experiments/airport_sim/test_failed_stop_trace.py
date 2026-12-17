"""Feed the bag-stop verifier local callbacks without creating a ROS node."""
import csv
from contextlib import nullcontext
import sys
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import Odometry
import pytest

import report_runs
import run_case
import verify_slot_stop as stop


def abort_s4(monkeypatch, output, *, owned=True, interrupt=None):
    node = Mock()
    node.readiness = None
    node.state.recovery_required = False
    node.state.nav_goal_id = 'a' * 32
    node.claim_next_goal.return_value = SimpleNamespace(waypoint_id='S4')
    node.create_publisher.return_value.get_subscription_count.return_value = 1
    node.get_clock.return_value.now.return_value.nanoseconds = 1_500_000_000
    monkeypatch.setattr(stop, 'NavigationServices', Mock())
    monkeypatch.setattr(stop, 'make_publisher', Mock())
    monkeypatch.setattr(stop, 'wait_plan', Mock())
    monkeypatch.setattr(stop, 'load_snapshot', lambda _: ('rev', None, None))
    snapshot = output.parent / 'cost_snapshot.json'
    snapshot.write_text('{"metadata":{"waypoints":{}}}')
    if owned:
        ledger = output.parent / 'follow-ownership'
        ledger.mkdir()
        (ledger / 'base.xml').touch()

    def publish(topic, msg):
        for call in node.create_subscription.call_args_list:
            if call.args[1] == topic:
                call.args[2](msg)

    def wait(_, predicate, timeout, reason):
        pose = Odometry()
        pose.header.stamp.sec = 1
        pose.pose.pose.orientation.w = 1.
        if reason == 'Arrival timeout':
            pose.header.stamp.nanosec = 500_000_000
            pose.pose.pose.position.x = .1
            for action, uid, state in [('follow_path', 'b' * 32, 2), ('navigate_to_pose', 'a' * 32, 6)]:
                item = GoalStatus(status=state)
                item.goal_info.goal_id.uuid = list(bytes.fromhex(uid))
                publish(f'/{action}/_action/status', GoalStatusArray(status_list=[item]))
        publish('/airport/world_odom', pose)
        assert predicate()
        if interrupt and reason == 'Arrival timeout':
            raise interrupt

    monkeypatch.setattr(stop, 'wait', wait)
    stop.trial(node, snapshot, output)


@pytest.mark.parametrize('owned', [True, False])
def test_failed_trial_preserves_observed_rows_only(monkeypatch, tmp_path, owned):
    output = tmp_path / ('one-bag-stop.json' if owned else 'slot-stop.json')
    with pytest.raises(RuntimeError, match='recovery at S4'):
        abort_s4(monkeypatch, output, owned=owned)
    with output.with_suffix('.failed.trajectory.csv').open() as stream:
        rows = list(csv.DictReader(stream))
        assert [row['stamp_ns'] for row in rows] == ['1000000000', '1500000000']
        assert rows[-1]['x_m'] == '0.1'
    with output.with_suffix('.failed.actions.csv').open() as stream:
        actions = [(r['action'], r['uuid'], r['status']) for r in csv.DictReader(stream)]
    expected = [('navigate_to_pose', 'a' * 32, '6')]
    if owned:
        expected.insert(0, ('follow_path', 'b' * 32, '2'))
    assert actions == expected
    for suffix in ('.json', '.actions.csv', '.trajectory.csv', '.stationary.csv', '.audit.json'):
        assert not output.with_suffix(suffix).exists()
    with pytest.raises(FileNotFoundError):
        report_runs.audit_current_trial(tmp_path, output.stem, require_bag_loss_trace=True)


@pytest.mark.parametrize('blocked, remaining', [('actions', 'trajectory'), ('trajectory', 'actions')])
def test_partial_archive_retains_original_exception(monkeypatch, tmp_path, blocked, remaining):
    output = tmp_path / 'one-bag-stop.json'
    previous = output.with_suffix(f'.failed.{blocked}.csv')
    previous.write_text('previous trial')
    interrupt = KeyboardInterrupt()
    with pytest.raises(KeyboardInterrupt) as failure:
        abort_s4(monkeypatch, output, interrupt=interrupt)
    assert failure.value is interrupt
    assert previous.read_text() == 'previous trial'
    assert output.with_suffix(f'.failed.{remaining}.csv').is_file()
    assert any(previous.name in note for note in failure.value.__notes__)


@pytest.mark.parametrize('suffix', ['.failed.actions.csv', '.failed.trajectory.csv'])
def test_trial_requires_fresh_diagnostic_paths(monkeypatch, tmp_path, suffix):
    (tmp_path / ('slot-stop' + suffix)).touch()
    monkeypatch.setattr(run_case, 'reserve_trial', nullcontext)
    monkeypatch.setattr(run_case, 'require_airport_sim', lambda: None)
    monkeypatch.setattr(run_case.subprocess, 'Popen', lambda *a, **kw: pytest.fail('process started'))
    monkeypatch.setattr(sys, 'argv', ['run_case.py', 'slot-stop', str(tmp_path)])
    with pytest.raises(FileExistsError, match='failed'):
        run_case.main()


def test_slot_stop_rechecks_after_stationary_window():
    # Canceled parent was confirmed before the two-second stationary window.
    previous = SimpleNamespace(nav_goal_id='parent', check=1)
    current = SimpleNamespace(nav_goal_id='parent', check=2)
    bridge = Mock()
    bridge.lookup.return_value = current
    bridge.last_report = SimpleNamespace(
        lookup=current, observation=stop.NavigationObservation.NO_ACTIVE_GOAL,
        no_pending_dispatch=True)
    bridge.bag_resume.return_value = {'slots': [1], 'ready': True}
    assert stop.confirm_stop(None, bridge, [], 'parent', previous) == current
    bridge.lookup.assert_called_once()
    bridge.bag_resume.assert_called_once()
    bridge.approve_retry.assert_not_called()


@pytest.mark.parametrize('problem', ['old', 'foreign', 'mismatched', 'pending', 'expired', 'lost'])
def test_slot_stop_rejects_invalid_refresh(problem):
    previous = SimpleNamespace(nav_goal_id='parent', check=1)
    current = SimpleNamespace(nav_goal_id='other' if problem == 'foreign' else 'parent', check=2)
    bridge = Mock()
    bridge.lookup.return_value = previous if problem == 'old' else current
    bridge.last_report = SimpleNamespace(
        lookup=previous if problem in ('old', 'mismatched') else current,
        observation=stop.NavigationObservation.NO_ACTIVE_GOAL,
        no_pending_dispatch=problem != 'pending')
    bridge.bag_resume.return_value = None if problem == 'lost' else {
        'slots': [1], 'ready': problem != 'expired'}
    with pytest.raises(RuntimeError):
        stop.confirm_stop(None, bridge, [], 'parent', previous)
    bridge.approve_retry.assert_not_called()


def test_unknown_refresh_waits_for_odometry_then_checks_a_new_id(monkeypatch):
    poses = [(0, None)]
    previous = SimpleNamespace(nav_goal_id='parent', check=1)
    bridge = Mock()
    ids = iter((2, 3))

    def query():
        request = SimpleNamespace(nav_goal_id='parent', check=next(ids))
        settled = request.check == 3
        state = stop.NavigationObservation
        bridge.last_report = SimpleNamespace(
            lookup=request, observation=state.NO_ACTIVE_GOAL if settled else state.UNKNOWN,
            no_pending_dispatch=settled)
        return request

    def advance(node, predicate, timeout, reason):
        if not predicate():
            poses.append((300_000_000, None))
        assert predicate()

    bridge.lookup.side_effect = query
    bridge.bag_resume.return_value = {'slots': [1], 'ready': True}
    monkeypatch.setattr(stop, 'wait', advance)
    assert stop.confirm_stop(None, bridge, poses, 'parent', previous).check == 3
    assert len(poses) == 2
    bridge.bag_resume.assert_called_once()
    bridge.approve_retry.assert_not_called()

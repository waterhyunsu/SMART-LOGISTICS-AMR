"""Unit checks for the opt-in negative BENCH scenario. No ROS initialization."""
from types import SimpleNamespace

import pytest

from .bench_navigator import _Child, _check_abort


UPPER = '11' * 16
LOWER = '22' * 16


def synthetic_handle(uid=LOWER):
    return SimpleNamespace(
        goal_id=SimpleNamespace(uuid=bytes.fromhex(uid)), aborted=False,
        request=SimpleNamespace(controller_id='CaptureOnly', path=SimpleNamespace(poses=[0])))


def test_inject_progress_failure_and_reset():
    follow = pytest.importorskip('nav2_msgs.action').FollowPath
    child = _Child()
    with pytest.raises(ValueError):
        child.reset(True, abort=True)
    child.reset(False, abort=True)
    handle = synthetic_handle()
    handle.abort = lambda: setattr(handle, 'aborted', True)
    result = child.capture(handle)
    assert handle.aborted and result.error_code == follow.Result.FAILED_TO_MAKE_PROGRESS
    assert child.done.is_set() and child.started.is_set() and child.aborted_goal == LOWER
    child.reset(False)
    assert child.aborted_goal is None and not child.abort_requested
    # A malformed or repeated ID cannot produce successful abort evidence.
    child.capture(handle)
    assert not child.done.is_set()


@pytest.mark.parametrize('fault', ['wrong_upper', 'wrong_lower', 'extra', 'success',
                                   'lost', 'same_uuid', 'pending', 'canceled'])
def test_abort_needs_both_exact_terminal_uuids(fault):
    status = pytest.importorskip('action_msgs.msg').GoalStatus
    child = _Child()
    child.aborted_goal = LOWER
    child.seen.add(bytes.fromhex(LOWER))
    child.done.set()
    parent = SimpleNamespace(goal_id=UPPER, poll=lambda: 'aborted')
    evidence = dict(navigate_to_pose={UPPER: status.STATUS_ABORTED},
                    follow_path={LOWER: status.STATUS_ABORTED})
    _check_abort(child, parent, {UPPER}, evidence)
    if fault == 'wrong_upper':
        evidence['navigate_to_pose'] = {LOWER: status.STATUS_ABORTED}
    elif fault == 'wrong_lower':
        evidence['follow_path'] = {UPPER: status.STATUS_ABORTED}
    elif fault == 'extra':
        evidence['follow_path']['33' * 16] = status.STATUS_EXECUTING
    elif fault == 'success':
        evidence['follow_path'][LOWER] = status.STATUS_SUCCEEDED
    elif fault == 'lost':
        parent.poll = lambda: 'lost'
    elif fault == 'same_uuid':
        child.seen = {bytes.fromhex(UPPER)}
        child.aborted_goal = UPPER
        evidence['follow_path'] = {UPPER: status.STATUS_ABORTED}
    elif fault == 'pending':
        child.done.clear()
    elif fault == 'canceled':
        child.canceled = True
    with pytest.raises(RuntimeError, match='abort evidence'):
        _check_abort(child, parent, {UPPER}, evidence)

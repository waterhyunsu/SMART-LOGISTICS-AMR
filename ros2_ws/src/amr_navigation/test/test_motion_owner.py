from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus

from amr_navigation.motion_owner import MotionOwner


GOAL = 'ab' * 16
CHILD = 'cd' * 16
OTHER = 'ef' * 16


def test_no_release_without_complete_owned_controller_results():
    owner = MotionOwner()
    sender = Mock()
    assert owner.send(GOAL, CHILD, sender)
    assert not owner.send(GOAL, CHILD, sender)
    assert not owner.idle(GOAL)
    owner.seal(GOAL)
    assert not owner.send(GOAL, OTHER, sender)
    sender.assert_called_once()
    assert not owner.finish(OTHER, CHILD, GoalStatus.STATUS_CANCELED)
    assert not owner.finish(GOAL, CHILD, GoalStatus.STATUS_CANCELING)
    assert not owner.idle(GOAL)
    assert owner.finish(GOAL, CHILD, GoalStatus.STATUS_CANCELED)
    assert owner.idle(GOAL)
    assert not owner.send(GOAL, OTHER, sender)


def test_unknown_dispatch_stays_pending():
    owner = MotionOwner()
    with pytest.raises(RuntimeError):
        owner.send(GOAL, CHILD, Mock(side_effect=RuntimeError))
    owner.seal(GOAL)
    assert not owner.idle(GOAL)
    owner.seal(OTHER)
    assert not owner.idle(OTHER)


def test_unrelated_controller_vetoes_idle():
    owner = MotionOwner()
    assert owner.send(GOAL, CHILD, Mock())
    assert owner.send(OTHER, GOAL, Mock())
    owner.seal(GOAL)
    assert owner.finish(GOAL, CHILD, GoalStatus.STATUS_ABORTED)
    assert not owner.idle(GOAL)
    assert owner.finish(OTHER, GOAL, GoalStatus.STATUS_SUCCEEDED)
    assert owner.idle(GOAL)
    assert not owner.idle(OTHER)

from math import inf, nan

import pytest

from .session import Session, ZERO


def inputs(s, t, skip=None, stopped=True):
    for topic in ('scan', 'imu', 'odom'):
        if topic != skip:
            s.sample(topic, t, t, stopped=stopped)


def prepared():
    s = Session()
    for t in (.8, .85, .9, .95, 1.):
        inputs(s, t)
    assert s.begin(1., 1.)
    return s


def test_requires_current_stop_and_feedback():
    s = Session()
    for i in range(10):
        inputs(s, 1. + .05*i, skip='imu')
    assert not s.begin(1.45, 1.45)
    inputs(s, 1.50, stopped=False)
    for t in (1.55, 1.60, 1.65):
        inputs(s, t)
    assert not s.begin(1.65, 1.65)
    inputs(s, 1.7)
    assert s.begin(1.7, 1.7)
    assert not s.begin(1.7, 1.7)


def test_admits_changing_curved_motion_and_one_goal_only():
    s = prepared()
    for i in range(1, 81):
        t = 1. + i * .05
        inputs(s, t, stopped=False)
        pair = (.08 + .02 * (i % 2), .30 - .01 * i)
        assert s.command(t, t, t, pair) == pair
    assert s.command(5.01, 5.01, 5.01, ZERO) == ZERO
    assert s.reason == 'zero'
    inputs(s, 5.02)
    assert s.command(5.02, 5.02, 5.02, (.1, 0.)) == ZERO
    assert not s.begin(5.02, 5.02)


@pytest.mark.parametrize('bad', [(nan, 0.), (-.1, 0.), (.21, 0.), (0., -inf), (0., .81)])
def test_bad_command_latches(bad):
    s = prepared()
    assert s.command(1., 1., 1., bad) == ZERO
    assert s.reason
    assert s.command(1.01, 1.01, 1.01, (.1, .1)) == ZERO


@pytest.mark.parametrize('topic', ['scan', 'imu', 'odom'])
def test_hung_stream_expires_with_other_streams_live(topic):
    s = prepared()
    for i in range(1, 14):
        t = 1 + .05*i
        inputs(s, t, skip=topic)
        s.command(t, t, t, (.1, .2))
    assert s.reason == topic
    inputs(s, 1.7)
    assert s.command(1.7, 1.7, 1.7, (.1, .1)) == ZERO


@pytest.mark.parametrize('bad', [0., .84, 1.02, nan, inf])
def test_stale_or_future_header_is_not_restamped(bad):
    s = prepared()
    assert s.command(1., 1., bad, (.1, .2)) == ZERO
    assert s.reason == 'stamp'


def test_duplicate_smoother_tick_cannot_forward_change_or_refresh_lease():
    s = prepared()
    assert s.command(1., 1., 1., (.1, .2)) != ZERO
    prior = s.last_command
    inputs(s, 1.1)
    assert s.command(1.1, 1.1, 1., (.2, .4)) is None
    assert s.duplicates == 1 and s.last_command == prior and not s.reason
    inputs(s, 1.21)
    assert s.command(1.21, 1.21, 1.21, (.1, .1)) == ZERO
    assert s.reason == 'command'


def test_zero_still_stops_on_repeated_header():
    s = prepared()
    assert s.command(1., 1., 1., (.1, .2)) != ZERO
    assert s.command(1.01, 1.01, 1., ZERO) == ZERO
    assert s.reason == 'zero'


def test_reversed_header_latches():
    s = prepared()
    assert s.command(1.05, 1.05, 1.04, (.1, .2)) != ZERO
    assert s.command(1.06, 1.06, 1.03, (.1, .2)) == ZERO
    assert s.reason == 'stamp'


def test_expiry_cannot_be_hidden_by_late_callback():
    s = prepared()
    inputs(s, 1.1)
    assert s.command(1.1, 1.1, 1., (.1, .2)) != ZERO
    inputs(s, 1.16)
    assert s.command(1.21, 1.21, 1.21, (.1, .2)) == ZERO
    assert s.reason == 'command'


def test_paused_sim_and_rollback_fail_closed():
    s = prepared()
    assert s.command(1., 1., 1., (.1, .1)) != ZERO
    s.check(1.21, 1.)
    assert s.reason
    s = prepared()
    s.check(1.1, .9)
    assert s.reason == 'clock'


def test_clock_advancement_without_new_data_and_discontinuity():
    s = prepared()
    s.check(1.02, 1.51)
    assert s.reason
    s = prepared()
    s.sample('odom', 1.3, 1.3, stopped=True)
    assert s.reason == 'odom'

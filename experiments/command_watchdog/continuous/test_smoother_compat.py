"""Synthetic stop tails and D trace format, no ROS or device endpoints."""

from dataclasses import replace
from io import StringIO

import pytest

from experiments.command_watchdog.continuous.smoother_compat import (
    Observation, StopAction, assess_tail, audit,
)

GOAL = bytes(range(16))
UP = b'u' * 16
DOWN = b'd' * 24
MS = 1_000_000
PREVIOUS = Observation(GOAL, DOWN, 1000*MS, 1010*MS, 310*MS, .03, -.10)
UPSTREAM = Observation(GOAL, UP, 1050*MS, 1060*MS, 360*MS, 0, 0)
FIRST = Observation(GOAL, DOWN, 1050*MS, 1070*MS, 370*MS, .005, -.05)
ZERO = Observation(GOAL, DOWN, 1050*MS, 1120*MS, 420*MS, 0, 0)
BOUND = dict(goal=GOAL, upstream_gid=UP, checked_gid=DOWN)


def test_stop_substep_and_same_stamp_never_request_motion():
    # 20 Hz with 0.50 m/s² and 1.00 rad/s² deceleration.
    for previous, current in ((PREVIOUS, FIRST), (FIRST, ZERO)):
        assert assess_tail(previous, UPSTREAM, current, **BOUND) is StopAction.REVOKE


@pytest.mark.parametrize('source, current', [
    (None, FIRST),
    (replace(UPSTREAM, w=.001), FIRST),
    (replace(UPSTREAM, gid=b''), FIRST),
    (replace(UPSTREAM, goal=bytes(16)), FIRST),
    (UPSTREAM, replace(FIRST, gid=b'x' * 24)),
    (UPSTREAM, replace(FIRST, stamp_ns=1051*MS)),
    (UPSTREAM, replace(FIRST, stamp_ns=1000*MS)),
    (UPSTREAM, replace(FIRST, mono_ns=360*MS)),
    (UPSTREAM, replace(FIRST, mono_ns=405*MS)),
    (UPSTREAM, replace(FIRST, wall_ns=1200*MS, mono_ns=500*MS)),
    (UPSTREAM, replace(FIRST, wall_ns=1190*MS, mono_ns=505*MS)),
    (UPSTREAM, replace(FIRST, v=.03, w=-.10)),
    (UPSTREAM, replace(FIRST, v=.031)),
    (UPSTREAM, replace(FIRST, w=.001)),
    (UPSTREAM, replace(FIRST, w=float('nan'))),
])
def test_unverified_stop_replay_or_mixed_turn_stays_faulted(source, current):
    assert assess_tail(PREVIOUS, source, current, **BOUND) is StopAction.INVALIDATE


HEADER = 'topic,received,stamp_ns,v,w,status,publisher\n'


def test_downstream_trace_is_descriptive_only():
    counts = audit(StringIO(HEADER +
                            'checked,1,100,.10,.25,,\n'
                            'checked,2,110,.03,-.10,,\n'
                            'terminal,3,0,0,0,5,\n'
                            'checked,4,120,.005,-.05,,\n'
                            'checked,5,120,0,0,,\n'
                            f'checked,6,120,.01,0,,{DOWN.hex()}\n'
                            'checked,7,119,.03,.003,,\n'))
    assert counts == dict(checked=6, terminal=1, missing_gid=5, outside_field_limits=1,
                          substep_within_limits=2, regressing_stamp=1, repeated_stamp=2,
                          repeated_decelerating=1)


@pytest.mark.parametrize('body', [
    '', 'terminal,1,0,0,0,6,\n', 'checked,1,0,0,0,,\n', 'checked,1,1,nan,0,,\n',
    'checked,1,1,0,0,,abc\n', 'checked,2,1,0,0,,\nchecked,1,2,0,0,,\n',
])
def test_malformed_or_absent_trace(body):
    with pytest.raises(ValueError):
        audit(StringIO(HEADER + body))

"""Offline checks for D's post-terminal stop evidence. No ROS required."""
import uuid

import pytest

from amr_navigation.stop_evidence import (ChildGoals, CommandTail, StopEvidence,
                                          expected_tail_ticks)

# SIM guard values from experiments/nav2_guard_sim/world.launch.py (not field limits).
DECEL_LIN, DECEL_ANG, HZ = .5, 1., 20.
GID = uuid.uuid4().bytes
GOAL = uuid.uuid4().hex


def ramp(v, w, stamp, start, *, decel_lin=DECEL_LIN, decel_ang=DECEL_ANG, hz=HZ):
    """Jazzy OPEN_LOOP smoother output toward zero, reusing one input stamp."""
    out, t = [], start
    while v or w:
        v = max(0., v - decel_lin / hz) if v > 0 else min(0., v + decel_lin / hz)
        w = max(0., w - decel_ang / hz) if w > 0 else min(0., w + decel_ang / hz)
        v, w = round(v, 9), round(w, 9)
        t += 1 / hz
        out.append((stamp, v, w, t))
    return out


def test_six_nonzero_ticks_from_sim_cruise_speed():
    # 0.16 m/s at 0.5 m/s^2 and 20 Hz: 0.135 ... 0.010, then exactly zero.
    assert expected_tail_ticks(.16, 0., DECEL_LIN, DECEL_ANG, HZ) == 6
    assert expected_tail_ticks(.16, .6, DECEL_LIN, DECEL_ANG, HZ) == 11
    assert expected_tail_ticks(0., 0., DECEL_LIN, DECEL_ANG, HZ) == 0
    ticks = ramp(.16, 0., 10, 0.)
    assert sum(1 for _, v, w, _ in ticks if v or w) == 6


def test_cancel_tail_is_classified_and_settles():
    tail = CommandTail(DECEL_LIN, DECEL_ANG, HZ)
    tail.upstream(9, .16, 0., .0)
    tail.downstream(9, .16, 0., .01)
    tail.parent_terminal(.02)
    tail.upstream(10, 0., 0., .03)  # controller zero on cancel
    for stamp, v, w, t in ramp(.16, 0., 10, .03):
        tail.downstream(stamp, v, w, t)
    assert tail.tail == 6 and not tail.violations
    assert not tail.settled(tail.done_at + .05, .1)
    assert tail.settled(tail.done_at + .1, .1)


def test_tail_on_old_stamp_after_velocity_timeout():
    # Upstream silent: the smoother zeroes the target and keeps the last stamp.
    tail = CommandTail(DECEL_LIN, DECEL_ANG, HZ)
    tail.upstream(5, .16, 0., 0.)
    tail.downstream(5, .16, 0., .01)
    tail.parent_terminal(.02)
    for stamp, v, w, t in ramp(.16, 0., 5, .2):
        tail.downstream(stamp, v, w, t)
    assert not tail.violations and tail.done_at


@pytest.mark.parametrize('case,reason', [
    ('new_stamp', 'newer'), ('increase', 'increased'), ('restart', 'after the tail'),
    ('flip', 'direction'), ('upstream', 'upstream non-zero'),
])
def test_late_command_is_never_a_tail(case, reason):
    tail = CommandTail(DECEL_LIN, DECEL_ANG, HZ)
    tail.upstream(9, .16, .2, 0.)
    tail.downstream(9, .16, .2, .01)
    tail.parent_terminal(.02)
    tail.upstream(10, 0., 0., .03)
    tail.downstream(10, .135, .15, .08)
    if case == 'new_stamp':
        tail.downstream(11, .11, .1, .13)
    elif case == 'increase':
        tail.downstream(10, .14, .1, .13)
    elif case == 'restart':
        tail.downstream(10, 0., 0., .13)
        tail.downstream(10, .05, 0., .18)
    elif case == 'flip':
        tail.downstream(10, .11, -.1, .13)
    else:
        tail.upstream(12, .05, 0., .13)
    assert any(reason in v for v in tail.violations)
    assert not tail.settled(5., .1)


def test_tail_longer_than_limits_is_rejected():
    tail = CommandTail(DECEL_LIN, DECEL_ANG, HZ)
    tail.upstream(9, .16, 0., 0.)
    tail.downstream(9, .16, 0., .01)
    tail.parent_terminal(.02)
    tail.upstream(10, 0., 0., .03)
    for i in range(10):  # a ramp that refuses to decay
        tail.downstream(10, .16 - 1e-4 * (i + 1), 0., .05 * (i + 1))
    assert any('longer' in v for v in tail.violations)


def test_child_goal_rules():
    children = ChildGoals(('follow_path',))
    a, b = uuid.uuid4().bytes, uuid.uuid4().bytes
    children.record('follow_path', GID, [(a, 2)])
    assert children.active()
    children.record('follow_path', GID, [(a, 5)])
    children.parent_terminal(1.)
    assert not children.active() and not children.violations
    children.record('follow_path', GID, [(b, 2)])
    assert 'started after terminal' in children.violations[-1]
    other = ChildGoals(('follow_path',))
    other.record('follow_path', GID, [(a, 2)])
    other.record('follow_path', uuid.uuid4().bytes, [(a, 4)])
    assert 'publisher changed' in other.violations[-1]
    other.record('follow_path', GID, [(a, 5)])
    other.record('follow_path', GID, [(a, 4)])
    assert 'terminal child goal changed' in other.violations[-1]


def test_report_needs_every_positive_proof():
    evidence = StopEvidence(GOAL, decel_lin=DECEL_LIN, decel_ang=DECEL_ANG, frequency=HZ,
                            downstream=('smoothed', 'checked'))
    child = uuid.uuid4().bytes
    evidence.children.record('follow_path', GID, [(child, 2)])
    evidence.upstream(9, .16, 0., 0., publisher_gid=GID)
    for name in ('smoothed', 'checked'):
        evidence.downstream(name, 9, .16, 0., .01, publisher_gid=GID)
    first = evidence.report(.02, local_queue_empty=True)
    assert not first['no_active_goal'] and not first['no_pending_dispatch']
    evidence.parent_terminal(.02, publisher_gid=GID)
    evidence.upstream(10, 0., 0., .03, publisher_gid=GID)
    for stamp, v, w, t in ramp(.16, 0., 10, .03):
        for name in ('smoothed', 'checked'):
            evidence.downstream(name, stamp, v, w, t, publisher_gid=GID)
    pending = evidence.report(1., local_queue_empty=True)
    assert not pending['no_active_goal'] and '1 child goal(s) active' in pending['reasons']
    evidence.children.record('follow_path', GID, [(child, 5)])
    assert evidence.report(1., local_queue_empty=False)['no_pending_dispatch'] is False
    final = evidence.report(1., local_queue_empty=True)
    assert final['no_active_goal'] and final['no_pending_dispatch']
    assert final['tail_counts'] == {'smoothed': 6, 'checked': 6} and not final['reasons']


def test_invalid_inputs_fail_closed():
    with pytest.raises(ValueError):
        StopEvidence('short', decel_lin=1, decel_ang=1, frequency=20)
    with pytest.raises(ValueError):
        expected_tail_ticks(.1, 0, 0, 1, 20)
    tail = CommandTail(DECEL_LIN, DECEL_ANG, HZ)
    tail.downstream(0, .1, 0., 0.)
    tail.upstream(3, float('nan'), 0., 0.)
    assert len(tail.violations) == 2


def test_offline_log_classification():
    from amr_navigation.stop_evidence import classify_rows
    rows = [dict(topic='upstream', received=0., stamp_ns=9, v=.16, w=0.),
            dict(topic='checked', received=.01, stamp_ns=9, v=.16, w=0.),
            dict(topic='terminal', received=.02, stamp_ns=0, v=0, w=0, status=5),
            dict(topic='upstream', received=.03, stamp_ns=10, v=0., w=0.)]
    rows += [dict(topic='checked', received=t, stamp_ns=s, v=v, w=w)
             for s, v, w, t in ramp(.16, 0., 10, .03)]
    rows.append(dict(topic='checked', received=.49, stamp_ns=11, v=0., w=0.))
    for row in rows:
        row['publisher'] = GID.hex()
    leg = classify_rows(rows, decel_lin=DECEL_LIN, decel_ang=DECEL_ANG, frequency=HZ)[0]
    assert leg['tails']['checked'] == dict(tail_nonzero=6, reached_zero=True, settled=True,
                                           violations=[])
    assert leg['late_after_window'] == 0
    rows.append(dict(topic='checked', received=.5, stamp_ns=11, v=.05, w=0.))
    bad = classify_rows(rows, decel_lin=DECEL_LIN, decel_ang=DECEL_ANG, frequency=HZ)[0]
    assert bad['tails']['checked']['violations']
    rows[-1]['received'] = 3.
    later = classify_rows(rows, decel_lin=DECEL_LIN, decel_ang=DECEL_ANG, frequency=HZ)[0]
    assert later['late_after_window'] == 1 and not later['tails']['checked']['violations']


def test_trace_without_upstream_two_legs():
    """sim_trace records only the checked input. Two legs: success, then cancel."""
    from amr_navigation.stop_evidence import classify_rows
    rows = [dict(topic='checked', received=.0, stamp_ns=5, v=.05, w=.5),
            dict(topic='terminal', received=.01, stamp_ns=0, v=0, w=0, status=4)]
    rows += [dict(topic='checked', received=t, stamp_ns=s, v=v, w=w)
             for s, v, w, t in ramp(.05, .5, 6, .01)]
    rows += [dict(topic='checked', received=2. + k / 20, stamp_ns=100 + k, v=.16, w=0.)
             for k in range(5)]
    rows.append(dict(topic='terminal', received=2.3, stamp_ns=0, v=0, w=0, status=5))
    rows += [dict(topic='checked', received=t, stamp_ns=s, v=v, w=w)
             for s, v, w, t in ramp(.16, 0., 200, 2.3)]
    first, second = classify_rows(rows, decel_lin=DECEL_LIN, decel_ang=DECEL_ANG, frequency=HZ)
    assert first['tails']['checked']['tail_nonzero'] == 9
    assert not first['tails']['checked']['violations']
    assert first['late_after_window'] == 1  # the next leg's first command ends leg 1
    assert second['tails']['checked']['tail_nonzero'] == 6 and second['late_after_window'] == 0
    assert not second['tails']['checked']['violations']


def test_field_trace_12_24_interrupt():
    """Shape of the 12/24 shared-PC --interrupt trace: in-flight command, then a 6-tick ramp."""
    from amr_navigation.stop_evidence import classify_rows
    r = lambda t, s, v, w: dict(topic='checked', received=t, stamp_ns=s, v=v, w=w)
    rows = [r(571.512062854, 7371000000, .16, .10079698674028807),
            r(571.551995769, 7410000000, .16, .09302341002046079),
            dict(topic='terminal', received=571.600838675, stamp_ns=0, v=0., w=0., status=5),
            r(571.602599433, 7452000000, .16, .09302341002045786),
            r(571.641879154, 7491000000, .135, .043023410020457856),
            r(571.694316423, 7491000000, .11000000000000001, 0.),
            r(571.782433391, 7491000000, .08500000000000002, 0.),
            r(571.823263595, 7491000000, .06000000000000002, 0.),
            r(571.872600026, 7491000000, .03500000000000002, 0.),
            r(571.912136255, 7491000000, .010000000000000016, 0.),
            r(571.962143575, 7719000000, 0., 0.)]
    leg, = classify_rows(rows, decel_lin=DECEL_LIN, decel_ang=DECEL_ANG, frequency=HZ)
    tail = leg['tails']['checked']
    assert tail['violations'] == [] and tail['reached_zero'] and not tail['settled']
    assert not leg['upstream_observed'] and leg['publisher_missing']
    assert tail['tail_nonzero'] == 7  # one in-flight command + six same-stamp ramp ticks
    rows.insert(-1, r(571.93, 7600000000, .05, .2))  # a growing new command is never a tail
    bad, = classify_rows(rows, decel_lin=DECEL_LIN, decel_ang=DECEL_ANG, frequency=HZ)
    assert bad['tails']['checked']['violations']


@pytest.mark.parametrize('state', [None, 4, 5, 6, 0, 7, True])
def test_missing_or_retained_child_is_not_a_live_follow_path(state):
    evidence = StopEvidence(GOAL, decel_lin=.5, decel_ang=1., frequency=20.)
    if state is not None:
        evidence.children.record('follow_path', GID, [(uuid.uuid4().bytes, state)])
    evidence.upstream(9, .01, 0., .0, publisher_gid=GID)
    evidence.downstream('smoothed', 9, .01, 0., .0, publisher_gid=GID)
    evidence.parent_terminal(.01, publisher_gid=GID)
    evidence.downstream('smoothed', 9, 0., 0., .06, publisher_gid=GID)
    report = evidence.report(.25, local_queue_empty=True)
    assert not report['no_active_goal'] and not report['no_pending_dispatch']


@pytest.mark.parametrize('case', ['late', 'plateau', 'regress', 'no_upstream', 'no_previous'])
def test_tail_needs_timely_observations_and_decay(case):
    tail = CommandTail(.5, 1., 20.)
    if case != 'no_upstream':
        tail.upstream(9, .16, 0., .0)
    if case != 'no_previous':
        tail.downstream(9, .16, 0., .01)
    tail.parent_terminal(.02)
    if case == 'plateau':
        tail.downstream(9, .16, 0., .07)
        tail.downstream(9, .16, 0., .12)
    tail.downstream(9, 0., 0., {'late': 6., 'regress': .01}.get(case, .17))
    assert tail.violations and not tail.settled(8., .1)


@pytest.mark.parametrize('case', ['truncated', 'publisher_change', 'missing', 'infer'])
def test_incomplete_csv_never_settles(case):
    from amr_navigation.stop_evidence import classify_rows
    rows = [dict(topic='upstream', received=.0, stamp_ns=9, v=.05, w=0.),
            dict(topic='checked', received=.01, stamp_ns=9, v=.05, w=0.),
            dict(topic='terminal', received=.02, status=5),
            dict(topic='checked', received=.07, stamp_ns=9, v=.025, w=0.),
            dict(topic='checked', received=.12, stamp_ns=9, v=0., w=0.),
            dict(topic='checked', received=.23, stamp_ns=9, v=0., w=0.)]
    for row in rows:
        row['publisher'] = GID.hex()
    if case == 'truncated':
        rows.pop()
    elif case == 'publisher_change':
        rows[-1]['publisher'] = uuid.uuid4().hex
    elif case == 'missing':
        rows[-1]['publisher'] = ''
    elif case == 'infer':
        rows.pop(0)
    leg, = classify_rows(rows, decel_lin=.5, decel_ang=1., frequency=20.)
    assert not leg['tails']['checked']['settled']
    assert leg['publisher_changed'] == (case == 'publisher_change')


def test_inference_rejects_new_stamp_every_tick():
    from amr_navigation.stop_evidence import classify_rows
    rows = [dict(topic='checked', received=.01, stamp_ns=9, v=.16, w=0.),
            dict(topic='terminal', received=.02, status=5)]
    rows += [dict(topic='checked', received=t, stamp_ns=10 + i, v=v, w=w)
             for i, (_, v, w, t) in enumerate(ramp(.16, 0., 10, .03))]
    leg, = classify_rows(rows, decel_lin=.5, decel_ang=1., frequency=20.)
    assert 'stamp changed during ramp' in leg['tails']['checked']['violations']


@pytest.mark.parametrize('case', ['old_zero', 'different_upstream_stamp', 'old_upstream'])
def test_stale_command_is_not_stop_evidence(case):
    tail = CommandTail(.5, 1., 20.)
    tail.upstream(9, .01, 0., .0)
    tail.downstream(10 if case == 'different_upstream_stamp' else 9, .01, 0., .01)
    tail.parent_terminal(.02)
    if case == 'old_upstream':
        tail.upstream(8, 0., 0., .03)
    tail.downstream(8 if case == 'old_zero' else 10, 0., 0., .07)
    assert tail.violations and not tail.settled(.2, .1)


@pytest.mark.parametrize('goal', ['0' * 32, 'z' * 32])
def test_invalid_goal_uuid(goal):
    with pytest.raises(ValueError):
        StopEvidence(goal, decel_lin=1, decel_ang=1, frequency=20)

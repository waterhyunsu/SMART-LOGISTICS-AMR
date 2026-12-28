"""Synthetic monotonic clock, in-memory receiver, no ROS or devices."""
from dataclasses import replace
import math

import pytest

from .progress import PlanUpdate, ProgressFrame, ProgressObserver, _remaining
from .test_budget_bench import POINTS, Replay


GOAL, PLAN, REV = 'a' * 32, 'b' * 32, 'rev'
PATH = ((0., 0.), (1., 0.), (2., 0.))
UPDATE = PlanUpdate(GOAL, PLAN, REV, 10., PATH)


def frame(i, **changes):
    stamp = 10. + i * .05
    x = max(0, i - 1) * .001
    data = ProgressFrame(GOAL, PLAN, REV, 10., i+1, stamp, (x, 0., 0.),
                         i+1, stamp, (.02 if i else 0., 0.), (x, 0.))
    return replace(data, **changes)


def observer(path=PATH):
    return ProgressObserver(GOAL, PLAN, REV, path, PATH[-1])


def test_sum_absolute_travel_and_turn_across_pi_and_command_reversals():
    p = observer()
    p.sample(10., frame(0, odom=(0., 0., math.pi-.002)), UPDATE)
    p.sample(10.05, frame(1, odom=(.001, 0., -math.pi+.002), command=(.02, .1)))
    second = p.sample(10.1, frame(2, odom=(0., 0., math.pi-.002), command=(.03, -.1)))
    assert second.observed_m == pytest.approx(.002)
    assert second.issued_m == pytest.approx(.001)
    assert second.turn_rad == pytest.approx(.008)
    third = p.sample(10.15, frame(3, odom=(0., 0., math.pi-.002)))
    assert third.observed_m == pytest.approx(.002)
    assert third.issued_m == pytest.approx(.0025)
    assert third.turn_rad == pytest.approx(.01)


def test_oldest_input_and_held_command_until_observation_time():
    p = observer()
    p.sample(10., frame(0), UPDATE)
    sample = p.sample(10.06, frame(1, command_stamp=10.04))
    assert sample.stamp == 10.04
    assert sample.issued_m == pytest.approx(.02 * .02)
    sample = p.sample(10.1, frame(2, odom_stamp=10.09))
    assert sample.stamp == 10.09
    assert sample.issued_m == pytest.approx(.06 * .02)


@pytest.mark.parametrize('changes', [
    dict(goal_id='c'*32), dict(plan_id='c'*32), dict(revision='rev2'), dict(plan_stamp=10.05),
    dict(odom_seq=3), dict(command_seq=3), dict(odom_seq=1), dict(command_seq=1),
    dict(odom_stamp=10.), dict(command_stamp=10.), dict(odom_stamp=9.99),
    dict(command_stamp=9.99), dict(odom_stamp=10.06), dict(command_stamp=10.06),
    dict(odom=(0., math.nan, 0.)), dict(command=(math.inf, 0.)), dict(command=None),
    dict(odom=None), dict(map_xy=None), dict(map_xy=(.01, .081)),
])
def test_failure_latches_and_cannot_be_refreshed(changes):
    p = observer()
    assert p.sample(10., frame(0), UPDATE)
    assert p.sample(10.05, frame(1, **changes)) is None
    assert p.reason
    assert p.sample(10.1, frame(2)) is None


@pytest.mark.parametrize('now, valid', [(10.179999999, True), (10.18, False)])
def test_no_renewal_after_180ms_gap(now, valid):
    p = observer()
    assert p.sample(10., frame(0), UPDATE)
    assert bool(p.sample(now, frame(1, odom_stamp=now, command_stamp=now))) is valid


@pytest.mark.parametrize('bad', [
    None, replace(UPDATE, goal_id='c'*32), replace(UPDATE, plan_id='c'*32),
    replace(UPDATE, revision='rev2'), replace(UPDATE, stamp=9.82),
    replace(UPDATE, path=PATH[::2]), replace(UPDATE, path=()),
])
def test_first_update_is_the_fresh_granted_path(bad):
    assert observer().sample(10., frame(0), bad) is None


def test_map_path_ambiguity_and_duplicate_vertex():
    for path in (((0., 0.), (1., 1.), (0., 0.), (2., 0.)),
                 ((0., 0.), (0., 0.), (2., 0.))):
        p = observer(path)
        assert p.sample(10., frame(0), replace(UPDATE, path=path)) is None


def test_corner_and_arrival_do_not_use_straight_line_shortcuts():
    p = observer()
    p.sample(10., frame(0), UPDATE)
    path = ((0., 0.), (0., .1), (2., .1), (2., 0.))
    plan = replace(UPDATE, stamp=10.05, path=path)
    assert p.sample(10.05, frame(1, plan_stamp=10.05), plan).path == path
    assert _remaining(path, (0., .1)) == path[1:]
    assert _remaining(path, path[-1]) == (path[-1], path[-1])
    assert _remaining(path, (.04, .06)) is None  # tied projections on different segments
    assert p.sample(10.1, frame(2, plan_stamp=10.05, map_xy=path[-1])) is None
    assert p.reason == 'map pose discontinuity'


def test_one_hz_plan_and_twenty_hz_progress_feed_actual_memory_receiver(tmp_path):
    r = Replay(tmp_path/'progress.db')
    try:
        r.owner.grant('S1', 'S1', plan_id=PLAN, path=PATH)
        goal = r.owner.submit('S1', 'S1', REV)['goal_uuid']
        p = ProgressObserver(goal, PLAN, REV, PATH, POINTS['S1'][:2])
        for i in range(41):
            if i:
                r.t += .03  # Replay.tick adds another .02
            f = frame(i, goal_id=goal, odom_stamp=r.t, command_stamp=r.t)
            r.obs = replace(r.obs, pose=(*f.map_xy, 0.))
            update = None
            if i % 20 == 0:
                stamp = r.t
                update = PlanUpdate(goal, PLAN, REV, stamp, (f.map_xy, *PATH[1:]))
            progress = p.sample(r.t, replace(f, plan_stamp=stamp), update)
            assert progress and progress.stamp == r.t
            assert progress.path[0][0] == pytest.approx(f.map_xy[0])
            r.tick(progress)
        assert r.owner.get('S1')['state'] == 'NAVIGATING'
        assert r.bench.budget.planned_m == 2.
        r.tick(p.sample(r.t, None))
        assert r.bench.revoked and r.owner.get('S1')['state'] == 'REVIEW'
    finally:
        r.owner.close()


def test_late_command_cannot_replace_previously_charged_interval():
    p = observer()
    assert p.sample(10., frame(0), UPDATE)
    assert p.sample(10.07, frame(1))
    assert p.sample(10.1, frame(2, command_stamp=10.06)) is None
    assert p.reason == 'late command change'


@pytest.mark.parametrize('update', [UPDATE, replace(UPDATE, stamp=10.05, path=PATH[:-1]),
                                    replace(UPDATE, stamp=10.05, path=PATH[1:])])
def test_reused_or_disconnected_replan_rejected(update):
    p = observer()
    assert p.sample(10., frame(0), UPDATE)
    assert p.sample(10.05, frame(1, plan_stamp=update.stamp), update) is None


def test_plan_update_does_not_supply_missing_telemetry():
    p = observer()
    assert p.sample(10., frame(0), UPDATE)
    assert p.sample(11., frame(1, odom_stamp=11., command_stamp=11., plan_stamp=11.),
                    replace(UPDATE, stamp=11.)) is None


def test_moving_start_and_empty_identity_rejected():
    assert observer().sample(10., frame(0, command=(.01, 0.)), UPDATE) is None
    with pytest.raises(ValueError):
        ProgressObserver('0'*32, PLAN, REV, PATH, PATH[-1])


def test_hairpin_cannot_skip_the_outbound_segment():
    # Adjacent segments return to the same neighborhood via a distant vertex.
    assert _remaining(((0., 0.), (2., 0.), (0., .05)), (.5, .03)) is None
    assert _remaining(((0, 0), (10**200, 0)), (0, 0)) is None

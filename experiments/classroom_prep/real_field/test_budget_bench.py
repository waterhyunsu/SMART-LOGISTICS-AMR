"""Memory receiver only. The measured map, ROS network and real actuator stay out."""
from dataclasses import replace
import json
import math
from pathlib import Path
from types import SimpleNamespace
import subprocess

import pytest

from .budget_bench import BudgetBench, LegBudget, PlanSample, ROUTE, estimate
from .budget_trace import compare
from .navigation import FieldNavigation, NavigationError
from .test_navigation import initial_observation, odometry, FakeDriver, Transport

POINTS = dict(HOME=(0., 0., 0.), S1=(2., 0., 0.), S2=(3., 0., 0.),
              G1=(3., 2., 0.), G2=(0., 2., 0.))


class Replay:
    def __init__(self, path):
        self.t = 10.
        self.bench = BudgetBench(lambda a, b: min(*a, *b) >= 0.)
        self.owner = FieldNavigation(path, 'rev', POINTS, self.bench, self.bench,
                                     bench=True, clock=lambda: self.t, clock_ns=self.ns)
        self.obs = initial_observation(self.t, 'rev', POINTS['HOME'])
        self.tick()

    def ns(self):
        return round(self.t * 1e9)

    def tick(self, plan=None):
        self.t += .02
        gid = self.bench.goal_id if self.bench.state != 'idle' else None
        self.owner.step(replace(self.obs, stamp=self.t, goal_id=gid), plan=plan)

    def begin(self, dest='S1', expected=None):
        pid = f'{ROUTE[1:].index(dest)+1:032x}'
        a, b = self.obs.pose[:2], POINTS[dest][:2]
        self.owner.grant(dest, dest, plan_id=pid, path=expected or (a, b))
        ticket = self.owner.submit(dest, dest, 'rev')
        sample = PlanSample(ticket['goal_uuid'], pid, 'rev', self.t, (a, b), 0., 0., 0.)
        self.tick(sample)
        return sample


@pytest.fixture
def replay(tmp_path):
    r = Replay(tmp_path/'offline.db')
    yield r
    r.owner.close()


def test_bench_five_goals_independent_arrival(replay):
    r = replay
    for dest in ROUTE[1:]:
        assert r.owner.context()['waypoints'] == [dest]
        sample = r.begin(dest)
        cap = r.bench.budget
        assert estimate(cap.planned_m) == (cap.distance_m, cap.duration_s)
        r.tick(replace(sample, stamp=r.t))
        assert r.owner.get(dest)['state'] == 'NAVIGATING'
        assert cap is r.bench.budget
        r.obs = replace(r.obs, pose=POINTS[dest])
        r.bench.state = 'succeeded'
        r.tick(replace(sample, stamp=r.t, observed_m=cap.planned_m,
                       path=(POINTS[dest][:2],)*2))
        assert r.bench.revoked
        for _ in range(105):
            r.tick()
            r.owner.odometry(odometry(r.ns()), r.obs.odom_gid)
        assert r.owner.get(dest)['state'] == 'ARRIVED'
        assert r.bench.budget is None
    assert r.owner.context()['waypoints'] == []


@pytest.mark.parametrize('fault', [
    dict(goal_id='1'*32), dict(plan_id='2'*32), dict(revision='stale'),
    dict(observed_m=.2), dict(issued_m=.2), dict(turn_rad=6.65),
    dict(path=((0., 0.), (1., 1.), (2., 0.))), dict(path=((0., 0.), (1., -.01), (2., 0.))),
    dict(path=((0., 0.), (1., 0.))), dict(stamp=8.), dict(stamp=11.), dict(stamp=10.02),
    dict(issued_m=math.nan)])
def test_budget_fault_latches_review(replay, fault):
    r = replay
    sample = r.begin()
    r.tick(replace(replace(sample, stamp=r.t), **fault))
    assert r.bench.revoked and r.bench.state == 'canceled'
    assert r.owner.get('S1')['state'] == 'REVIEW'
    r.tick(replace(sample, stamp=r.t))
    assert not r.owner.context()['ready']


def test_shorter_replan_keeps_initial_allowance_and_counter_rollback_stops(replay):
    r = replay
    sample = r.begin()
    cap = r.bench.budget
    r.obs = replace(r.obs, pose=(1., 0., 0.))
    progress = replace(sample, stamp=r.t, path=((1., 0.), (2., 0.)), observed_m=1.)
    r.tick(progress)
    assert r.owner.get('S1')['state'] == 'NAVIGATING'
    assert r.bench.budget is cap
    r.tick(replace(progress, stamp=r.t, observed_m=.1))
    assert r.owner.get('S1')['state'] == 'REVIEW'


def test_missing_or_substituted_initial_plan(replay):
    r = replay
    r.begin(expected=((0., 0.), (1., 0.), (2., 0.)))
    assert r.bench.goal_id is None
    assert r.owner.get('S1')['state'] == 'REVIEW'


@pytest.mark.parametrize('now, valid', [(10.179999999, True), (10.18, False), (10.180000001, False)])
def test_plan_expiry_at_nanosecond_boundary(now, valid):
    ticket = SimpleNamespace(goal_uuid='a'*32, map_revision='rev')
    sample = PlanSample(ticket.goal_uuid, 'b'*32, 'rev', 10., ((0., 0.), (2., 0.)), 0., 0., 0.)
    bench = BudgetBench(lambda a, b: True)
    args = ticket, POINTS['HOME'], POINTS['S1']
    # First receipt, write-time recheck, then a new heartbeat after a gap.
    assert bench.check(sample, *args, now) is valid
    bench = BudgetBench(lambda a, b: True)
    assert bench.check(sample, *args, 10.)
    assert bench.current(now) is valid
    assert bench.check(replace(sample, stamp=now), *args, now) is valid


def test_initial_and_remaining_lengths_include_both_endpoint_segments(replay):
    sample = replay.begin()
    bench = BudgetBench(lambda a, b: True)
    ticket = SimpleNamespace(goal_uuid=sample.goal_id, map_revision=sample.revision)
    args = ticket, POINTS['HOME'], POINTS['S1']
    short = replace(sample, path=((.075, 0.), (1.925, 0.)))
    assert bench.check(short, *args, sample.stamp)
    assert bench.budget.planned_m == pytest.approx(2.)
    # Omitting either connector would put this replan below the cap.
    assert not bench.check(replace(short, stamp=sample.stamp+.02, issued_m=.2),
                           *args, sample.stamp+.02)


def test_sparse_plan_blocked_by_mid_segment_obstacle(replay):
    replay.bench._free_segment = lambda a, b: not min(a[0], b[0]) < 1 < max(a[0], b[0])
    replay.begin()
    assert replay.bench.goal_id is None
    assert replay.owner.get('S1')['state'] == 'REVIEW'


def test_expired_during_segment_check(replay):
    def slow(a, b):
        replay.t += .07
        return True

    replay.bench._free_segment = slow
    replay.begin()
    assert replay.bench.goal_id is None
    assert replay.owner.get('S1')['state'] == 'REVIEW'


def test_missing_update_no_resume(replay):
    replay.begin()
    replay.tick()
    assert replay.owner.get('S1')['state'] == 'REVIEW'


def test_forecast_exhausted_before_actual_timeout(replay):
    replay.begin()
    cap = replay.bench.budget
    assert not cap.fits(0., 0., cap.duration_s - 1., 1.)
    assert not cap.fits(0., 0., cap.duration_s - .1, 0.)


def test_slow_leg_crosses_short_limits_then_holds_when_return_margin_runs_out(replay):
    r = replay
    sample = r.begin()
    cap = r.bench.budget
    # 0.01 m/s for 106 synthetic seconds. The remaining metre still fits
    # at the allowed top speed. Same grant and counters throughout.
    for i in range(1, 5301):
        x = i * .0002
        r.obs = replace(r.obs, pose=(x, 0., 0.), stopped=False)
        progress = replace(sample, stamp=r.t, path=((x, 0.), (2., 0.)),
                           observed_m=x, issued_m=x)
        r.tick(progress)
    assert r.bench.budget is cap
    assert r.owner.get('S1')['state'] == 'NAVIGATING'
    # A pause consumes the original time budget even with fresh observations.
    r.obs = replace(r.obs, stopped=True)
    for _ in range(701):
        r.tick(replace(progress, stamp=r.t))
        if r.bench.revoked:
            break
    assert r.bench.revoked and r.t - cap.started < cap.duration_s
    assert r.owner.get('S1')['state'] == 'REVIEW'


def test_no_ordinary_transport_or_real_mode(tmp_path):
    b = BudgetBench(lambda *args: True)
    for transport, driver, bench in ((b, b, False), (b, FakeDriver(), True),
                                     (Transport(), b, True), (Transport(), FakeDriver(), True)):
        with pytest.raises(ValueError):
            FieldNavigation(tmp_path/'db', 'rev', POINTS, transport, driver, bench=bench)


def test_no_initial_grant_without_plan(replay):
    with pytest.raises(NavigationError):
        replay.owner.grant('S1', 'S1')


def test_projection_records_first_replan_stop():
    trace = dict(state=dict(mode='SIM', status='DONE', route=ROUTE, index=5),
                 track=[(i, i/2, 0., 0., 0.) for i in range(11)],
                 legs={name: dict(status=4, end_sample=3+2*i) for i, name in enumerate(ROUTE[1:])},
                 plans=[(i, [(0., 0.), (1., 0.)], 1+2*i) for i in range(5)])
    trace['plans'].insert(1, (0, [(0., 0.), (1., 0.)], 2))
    result = compare(trace)
    assert result['motion_authorized'] is False
    assert result['legs']['S1']['first_stop'] == 2
    assert result['legs']['S2']['first_stop'] is None
    trace['plans'][1] = (0, [(0., 0.)], 2)
    with pytest.raises(ValueError, match='bad path'):
        compare(trace)


@pytest.mark.parametrize('length', [.75, .79])
def test_f75_leg_budget_includes_terminal_half_turn(length):
    # F75는 도착 후 HOME을 바라보고, 복귀 후 원래 자세를 회복한다.
    # 각 구간의 예산은 독립적이다. 복귀 계획의 작은 우회도 포함한다.
    cap = LegBudget('goal', 'plan', 'rev', length, *estimate(length), 0.)
    assert (cap.distance_m, cap.duration_s) == (.90, 105)
    # 주행 마지막 6cm는 최소 접근 속도 0.01m/s로 감속한다.
    travel_s = (length - .06) / .03 + .06 / .01
    assert cap.fits(length - .06, 0., (length - .06) / .03, .06)
    assert cap.fits(length, math.pi, travel_s + math.pi / .10, 0.)
    assert not cap.fits(length, math.pi, 105., 0.)


def test_cpp_and_python_agree(tmp_path):
    src = Path(__file__).resolve().parents[2]/'command_watchdog/continuous/route_budget_test.cpp'
    command = tmp_path/'estimate'
    subprocess.run(['g++', '-std=c++17', str(src), '-o', str(command)], check=True)
    for length in [.16, .16001, .81, .90, .99, 1.2, 2., 4.28, 5., 5.001]:
        run = subprocess.run([str(command), '--estimate', str(length)], capture_output=True)
        if not .16 < length <= 5:
            with pytest.raises(ValueError):
                estimate(length)
            assert run.returncode == 2
        else:
            run.check_returncode()
            meters, seconds = estimate(length)
            assert json.loads(run.stdout) == dict(distance_m=meters, duration_s=seconds)

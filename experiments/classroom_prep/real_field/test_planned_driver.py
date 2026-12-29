"""Synthetic watchdog receipts. No hardware, nodes or real destinations."""
from dataclasses import replace
from concurrent.futures import ThreadPoolExecutor
import threading
import pytest

from .navigation import FieldNavigation, NavigationError
from .planned_driver import Feedback, PlannedDriver, Progress
from .progress import ProgressFrame, PlanUpdate
from .test_destinations import packet, EXTRA
from .test_navigation import initial_observation, odometry, Transport, Trial, FakeDriver


class Endpoint(Transport):
    def send(self, target, *, goal_id, admit, leg):
        self.leg = leg
        return super().send(target, goal_id=goal_id, admit=admit)


class Virtual:
    mode = 'BENCH'
    revoked = False
    released = False
    change = staticmethod(lambda report: report)

    def bind(self, binding):
        self.bound = binding
        return True

    def revoke(self, goal_id):
        self.revoked = True

    def exchange(self, heartbeat):
        assert self.bound == heartbeat.binding and not self.revoked
        self.beat = heartbeat
        now = self.ns()
        return self.change(Feedback(self.bound, heartbeat.seq, self.t, 'pending',
                                    0, now-50, now))

    def stopped(self, binding, seq):
        assert self.revoked
        now = self.ns()
        if not hasattr(self, 'halt'):
            self.halt = now - 100
        return self.change(Feedback(binding, seq, self.t, 'confirmed',
                                    self.halt, now-50, now))

    def release(self, binding):
        self.released = True
        return self.revoked and binding == self.bound


class Run(Virtual):
    def __init__(self, file):
        self.t = 10.
        self.i = 0
        self.pose = (0., 0., 0.)
        self.path = ((0., 0.), (2., 0.))
        self.id = 'a'*32
        self.nav = Endpoint()
        self.driver = PlannedDriver(self, lambda a, b: min(*a, *b) >= 0, clock=self.clock)
        self.owner = FieldNavigation(file, 'rev', {'HOME': self.pose, 'S1': (2., 0., 0.)},
                                     self.nav, self.driver, clock=self.clock,
                                     clock_ns=self.ns, bench=True)
        self.owner.step(initial_observation(self.t, 'rev', self.pose))

    def clock(self):
        return self.t

    def ns(self):
        return round(self.t*1e9)

    def begin(self):
        self.first = self.t
        self.owner.grant('id', 'S1', plan_id=self.id, path=self.path, plan_stamp=self.t)
        self.gid = self.owner.submit('id', 'S1', 'rev')['goal_uuid']
        self.update = PlanUpdate(self.gid, self.id, 'rev', self.t, self.path)
        self.tick()
        self.nav.state = 'active'

    def tick(self, cmd=(0., 0.), *, missing=False, dt=.05):
        self.t += dt
        self.i += 1
        self.owner.odometry(odometry(self.ns(), self.pose[0]), b'o'*16)
        obs = initial_observation(self.t, 'rev', self.pose)
        frame = ProgressFrame(self.gid, self.id, 'rev', self.first, self.i, self.t, self.pose,
                              self.i, self.t, cmd, self.pose[:2])
        self.owner.step(replace(obs, goal_id=self.nav.goal_id),
                        plan=None if missing else Progress(frame, self.update))
        self.update = None

    def state(self):
        return self.owner.get('id')['state']


@pytest.fixture
def run(tmp_path):
    r = Run(tmp_path/'owner.db')
    try:
        yield r
    finally:
        r.owner.close()


def test_continuous_leg_keeps_limits_through_early_zero_and_independent_stop(run):
    run.begin()
    for i in range(1334):
        run.pose = (i*.0015, 0., 0.)
        run.tick((.03, 0.))
    assert run.state() == 'NAVIGATING'
    assert run.bound.leg == run.nav.leg
    assert run.nav.leg.distance_m == pytest.approx(2.2)
    assert run.nav.leg.duration_s > 105
    run.pose = (2., 0., 0.)
    run.tick()
    assert run.revoked and not run.released
    run.nav.state = 'succeeded'
    for _ in range(50):
        run.tick(missing=True)
    assert run.state() == 'ARRIVED' and run.released
    assert run.owner.context()['waypoints'] == ['HOME']
    with pytest.raises(NavigationError):
        run.owner.reserve_logistics('out-at-S1')


@pytest.mark.parametrize('state', ['active', 'succeeded', 'canceling', 'pending'])
def test_inconsistent_motion_or_unrequested_state(run, state):
    run.begin()
    run.tick((.03, 0.))
    if state in ('active', 'succeeded'):
        run.pose = (2., 0., 0.)
    run.nav.state = state
    run.tick()
    assert run.state() == 'REVIEW' and run.revoked


@pytest.mark.parametrize('fault', ['early_restart', 'late_result', 'missing', 'delay',
                                   'jump', 'identity', 'obstacle', 'pending', 'stale',
                                   'bad_mode', 'seq', 'wrong_clock', 'ack', 'wrong_zero'])
def test_failure_retires_grant_never_goal_lock(run, fault):
    run.begin()
    run.tick((.03, 0.))
    if fault in ('early_restart', 'late_result'):
        run.tick()
        if fault == 'late_result':
            for _ in range(41):
                run.tick(missing=True)
        else:
            run.tick((.03, 0.))
    elif fault == 'missing':
        run.tick(missing=True)
    elif fault == 'delay':
        run.tick(dt=.18)
    elif fault == 'wrong_zero':
        run.change = lambda r: replace(r, zero_ack_ns=r.checked_ns+1)
        run.tick()
    else:
        if fault == 'jump':
            run.i += 1
        elif fault == 'identity':
            run.id = 'c'*32
        elif fault == 'bad_mode':
            run.mode = 'REAL'
        elif fault == 'obstacle':
            run.driver.monitor._free_segment = lambda a, b: False
        elif fault == 'pending':
            run.nav.state = 'pending'
        elif fault == 'stale':
            run.change = lambda r: replace(r, stamp=run.t-.18)
        elif fault == 'seq':
            run.change = lambda r: replace(r, seq=r.seq-1)
        elif fault == 'wrong_clock':
            run.change = lambda r: replace(r, read_ns=r.checked_ns-180_000_000)
        elif fault == 'ack':
            run.change = lambda r: replace(r, state='confirmed')
        run.tick((.03, 0.))
    assert run.state() == 'REVIEW'
    assert run.revoked and run.nav.canceled and not run.released
    assert run.owner.reservation() is None


@pytest.mark.parametrize('when', ['result', 'revoked', 'port_changed'])
def test_late_motion_or_owner_change_keeps_lock(run, when):
    run.begin()
    run.tick((.03, 0.))
    run.nav.state = 'aborted'
    if when != 'result':
        run.tick()
    if when == 'port_changed':
        run.mode = 'REAL'
        run.tick(missing=True)
    else:
        run.tick((.03, 0.))
    assert run.state() == 'REVIEW' and run.revoked and not run.released


def test_unverified_long_distance_and_bench_port_rejected(tmp_path):
    files, revision = packet(tmp_path/'map', extra={**EXTRA, 'G2': dict(x=.97, y=.65, yaw=0.)})
    with pytest.raises(ValueError, match='budget'):
        FieldNavigation(tmp_path/'a', revision, files, Transport(), FakeDriver())
    with pytest.raises(ValueError, match='mode mismatch'):
        FieldNavigation(tmp_path/'b', revision, files, Transport(),
                        PlannedDriver(Virtual(), lambda a, b: True, clock=lambda: 10.))


def test_expired_or_missing_plan_does_not_create_new_grant(run):
    for stamp in (None, 9.82, 10.01):
        with pytest.raises(NavigationError):
            run.owner.grant('id', 'S1', plan_id=run.id, path=run.path, plan_stamp=stamp)
    assert not run.owner.context()['ready']
    assert not run.nav.sent


def test_logistics_blocks_planning_and_even_a_fresh_plan_grant(run):
    assert run.owner.can_plan('S1')
    token = run.owner.reserve_logistics('loading')
    assert not run.owner.can_plan('S1')
    with pytest.raises(NavigationError):
        run.owner.grant('id', 'S1', plan_id=run.id, path=run.path, plan_stamp=run.t)
    assert run.owner.reservation() is None
    assert not run.nav.sent
    run.t += .05
    run.owner.step(initial_observation(run.t, 'rev', run.pose))
    assert run.owner.finish_logistics('loading', token, reconciled=True)
    assert run.owner.can_plan('S1')
    run.begin()
    assert run.owner.reservation().goal_uuid == run.gid


def test_logistics_excludes_local_grant_until_proven_idle_after_restart(tmp_path):
    db = tmp_path/'lock.db'
    t = Trial(db)
    token = t.app.reserve_logistics('m')
    assert t.app.context()['blocked_reason'] == 'owner_busy'
    assert not t.app.finish_logistics('m', token, reconciled=True)
    t.app.close()
    other = Trial(db)
    try:
        with pytest.raises(NavigationError):
            other.send()
        assert not other.app.finish_logistics('m', token)
        assert not other.app.finish_logistics('other', token, reconciled=True)
        assert other.app.finish_logistics('m', token, reconciled=True)
        other.send()
        with pytest.raises(NavigationError):
            other.app.reserve_logistics('more')
    finally:
        other.app.close()


def test_web_approval_and_logistics_race_preserve_one_owner(tmp_path):
    t = Trial(tmp_path/'lock.db')
    start = threading.Barrier(2)

    def attempt(call):
        start.wait()
        try:
            call()
            return True
        except NavigationError:
            return False

    try:
        with ThreadPoolExecutor(2) as pool:
            results = list(pool.map(attempt, [t.send, lambda: t.app.reserve_logistics('m')]))
        assert sorted(results) == [False, True]
    finally:
        t.app.close()


@pytest.mark.parametrize('gap', [.1101, .18, .1941, .313, .5526, .6208])
def test_owner_gap_never_replays_expired_motion(run, gap):
    """Synthetic observation intervals from stationary and BENCH timing traces."""
    run.begin()
    run.tick((.03, 0.))
    beat = run.beat
    run.tick((.03, 0.), dt=gap)
    if gap < .18:
        assert run.state() == 'NAVIGATING' and run.beat.seq == beat.seq + 1
        return
    assert run.revoked and run.nav.canceled and not run.released
    for _ in range(4):
        run.tick((.03, 0.))
    assert run.state() == 'REVIEW' and run.beat is beat and not run.released


class ExecutingRun(Run):
    """The endpoint cannot observe an executing goal before Nav2 receives it."""
    requires_executing = True

    def __init__(self, file):
        self.calls = []
        self.stops = []
        super().__init__(file)

    def preflight(self, beat):
        self.calls.append(('preflight', self.nav.state, beat.seq))
        return super().exchange(beat)

    def exchange(self, beat):
        self.calls.append(('live', self.nav.state, beat.seq))
        return super().exchange(beat)

    def revoke(self, goal_id):
        self.stops.append(('revoke', goal_id))
        super().revoke(goal_id)

    def stopped(self, binding, seq):
        self.stops.append(('stop', seq))
        return super().stopped(binding, seq)


@pytest.fixture
def staged(tmp_path):
    trial = ExecutingRun(tmp_path/'owner.db')
    try:
        yield trial
    finally:
        trial.owner.close()


def test_bind_and_pending_take_only_stationary_receipts(staged):
    staged.begin()
    assert staged.nav.sent == [(2., 0., 0.)]
    staged.nav.state = 'pending'
    staged.tick()
    assert staged.calls == [('preflight', 'idle', 1), ('preflight', 'pending', 2)]
    staged.nav.state = 'active'
    staged.tick()
    staged.tick((.03, 0.))
    assert staged.calls[2:] == [('live', 'active', 3), ('live', 'active', 4)]
    assert staged.state() == 'NAVIGATING' and staged.driver.moving


@pytest.mark.parametrize('order', ['terminal', 'zero', 'cancel'])
def test_terminal_drives_one_board_read_per_owner_tick(staged, order):
    """Revocation alone writes zero but cannot publish the next board group."""
    staged.begin()
    staged.tick()
    staged.tick((.03, 0.))
    assert staged.beat.seq == 3
    if order == 'cancel':
        staged.owner.cancel('id')
        staged.nav.state = 'canceled'
    elif order == 'terminal':
        staged.nav.state = 'aborted'
    staged.tick()
    assert staged.stops == [('revoke', staged.gid), ('stop', 4)]
    assert not staged.released
    if order == 'zero':
        staged.nav.state = 'aborted'
    staged.tick()
    assert staged.stops == [('revoke', staged.gid), ('stop', 4), ('stop', 5)]
    assert not staged.released and staged.beat.seq == 3


@pytest.mark.parametrize('fault', ['missing', 'stale', 'wrong_seq'])
def test_invalid_first_terminal_stop_holds_immediately(staged, fault):
    staged.begin()
    staged.tick()
    staged.nav.state = 'aborted'
    staged.change = lambda r: {
        'missing': None, 'stale': replace(r, stamp=staged.t-.18),
        'wrong_seq': replace(r, seq=r.seq-1),
    }[fault]
    staged.tick()
    assert staged.revoked and staged.nav.canceled and staged.state() == 'REVIEW'
    assert not staged.released and staged.beat.seq == 2


@pytest.mark.parametrize('case', ['missing', 'stale', 'foreign', 'confirmed'])
def test_preflight_failure_never_dispatches(staged, case):
    def corrupt(report):
        if case == 'missing':
            return None
        if case == 'stale':
            return replace(report, stamp=staged.t-.2)
        if case == 'foreign':
            return replace(report, binding=replace(report.binding, status_gid=b'v'*16))
        return replace(report, state='confirmed', zero_ack_ns=report.read_ns-1)

    staged.change = corrupt
    with pytest.raises(RuntimeError, match='driver reservation'):
        staged.begin()
    assert staged.calls == [('preflight', 'idle', 1)]
    assert not staged.nav.sent and staged.revoked and staged.state() == 'REVIEW'


@pytest.mark.parametrize('case', ['pending_motion', 'first_motion', 'lost_preflight', 'mode'])
def test_invalid_preflight_never_transitions_to_live(staged, case):
    staged.begin()
    if case in ('pending_motion', 'lost_preflight'):
        staged.nav.state = 'pending'
    if case == 'lost_preflight':
        staged.change = lambda _: None
    if case == 'mode':
        staged.requires_executing = False
    staged.tick((.03, 0.) if case.endswith('motion') else (0., 0.))
    assert all(call[0] == 'preflight' for call in staged.calls)
    assert staged.revoked and staged.nav.canceled and staged.state() == 'REVIEW'

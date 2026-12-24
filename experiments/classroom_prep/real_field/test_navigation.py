"""Local tests. No ROS node or link to actual hardware."""
from dataclasses import replace
from types import SimpleNamespace

import pytest
from mission_manager.navigation_commands import NavigationError
from .navigation import FieldNavigation, Observation

TARGETS = {'HOME': (0., 0., 0.), 'S1': (.85, 0., 0.)}


class FakeDriver:
    def __init__(self):
        self.goal = None
        self.denied = False
        self.revoked = []

    def bind(self, goal_id, status_gid):
        self.goal = goal_id
        self.status_gid = status_gid
        return not self.denied

    def revoke(self, goal_id):
        self.revoked.append(goal_id)

    def release(self, goal_id):
        if goal_id != self.goal or self.revoked[-1] != goal_id:
            return False
        self.goal = None
        return True


class Transport:
    status_gid = b'n' * 16

    def __init__(self):
        self.sent = []
        self.goal_id = None
        self.state = 'idle'
        self.online = True
        self.canceled = False

    def available(self):
        return self.online

    def send(self, target, *, goal_id, admit):
        if not admit():
            return None
        self.sent.append(target)
        self.state, self.goal_id = 'pending', goal_id
        return goal_id

    def poll(self):
        return self.state

    def cancel(self):
        self.canceled = True


def odometry(ns, x=0.):
    vector = SimpleNamespace(x=0., y=0., z=0.)
    pose = SimpleNamespace(position=SimpleNamespace(x=x, y=0., z=0.),
                           orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))
    header = SimpleNamespace(frame_id='odom', stamp=SimpleNamespace(
        sec=ns // 10**9, nanosec=ns % 10**9))
    return SimpleNamespace(header=header, child_frame_id='base_footprint',
                           pose=SimpleNamespace(pose=pose),
                           twist=SimpleNamespace(twist=SimpleNamespace(linear=vector, angular=vector)))


def initial_observation(stamp, revision, pose):
    return Observation(
        stamp=stamp, revision=revision, pose=pose, voltage=11.8,
        raw_near_hits=0, hw_ready=True, clearance=True, localized=True,
        navigation_ready=True, continuous_ready=True, brake_verified=True,
        comm_loss_verified=True, supervised=True, logistics_idle=True,
        stopped=True, no_active_goal=True, no_pending_dispatch=True, clock_ok=True,
        odom_gid=b'o' * 16)


@pytest.mark.parametrize('now, valid', [
    (9.999999999, False), (10., True), (10.179999999, True),
    (10.18, False), (10.180000001, False), (float('nan'), False)])
def test_observation_expires_at_180ms(now, valid):
    obs = initial_observation(10., 'v', TARGETS['HOME'])
    assert obs.valid(now, 'v') is valid


class Trial:
    def __init__(self, path, targets=TARGETS):
        self.points = targets
        self.driver = FakeDriver()
        self.nav = Transport()
        self.now = 10.0
        self.stamp_shift = 0
        self.data = initial_observation(self.now, 'v', targets['HOME'])
        self.app = FieldNavigation(path, 'v', targets, self.nav, self.driver,
                                   clock=lambda: self.now, clock_ns=self.ns, bench=True)
        self.tick()

    def ns(self):
        return round(self.now * 10**9) + self.stamp_shift

    def quiet(self, count=105, **changes):
        for _ in range(count):
            self.tick(**changes)
            self.app.odometry(odometry(self.ns()), self.data.odom_gid)

    def tick(self, **changes):
        self.now += .02
        obs = replace(self.data, stamp=self.now, goal_id=self.driver.goal)
        self.app.step(replace(obs, **changes))

    def send(self, dest='S1'):
        self.app.grant(dest, dest)
        return self.app.submit(dest, dest, 'v')

    def start(self, dest='S1'):
        receipt = self.send(dest)
        self.tick()
        assert receipt['goal_uuid'] == self.nav.goal_id == self.driver.goal
        assert self.driver.status_gid == self.nav.status_gid
        self.nav.state = 'active'
        self.tick(stopped=False, no_active_goal=False)
        assert self.app.get(dest)['state'] == 'NAVIGATING'

    def finish(self, dest):
        self.nav.state = 'succeeded'
        self.tick()
        assert self.driver.revoked[-1] == self.driver.goal
        assert self.app.get(dest)['state'] == 'NAVIGATING'
        self.data = replace(self.data, pose=self.points[dest])
        self.quiet()
        assert self.app.get(dest)['state'] == 'ARRIVED'
        assert self.driver.goal is None
        self.tick()


@pytest.fixture
def t(tmp_path):
    trip = Trial(tmp_path/'commands.db')
    yield trip
    trip.app.close()


def test_two_independent_goals(t):
    assert not t.app.context()['ready']
    with pytest.raises(NavigationError):
        t.send('HOME')
    t.start()
    t.app.submit('S1', 'S1', 'v')
    assert len(t.nav.sent) == 1
    t.finish('S1')
    with pytest.raises(NavigationError):
        t.app.submit('HOME', 'HOME', 'v')
    t.start('HOME')
    t.finish('HOME')
    assert t.nav.sent == [TARGETS['S1'], TARGETS['HOME']]
    assert not t.app.context()['ready'] and not t.app.context()['waypoints']


@pytest.mark.parametrize('condition', [
    {'raw_near_hits': 1}, {'voltage': 11.19}, {'pose': None}, {'clearance': False},
    {'navigation_ready': False}, {'supervised': False}, {'hw_ready': False},
    {'brake_verified': False}, {'comm_loss_verified': False}, {'logistics_idle': False},
    {'revision': 'new'}, {'continuous_ready': False}, {'localized': False},
    {'clock_ok': False}, {'clock_ok': None}])
def test_loss_after_acceptance_is_sticky(t, condition):
    t.start()
    t.tick(**condition)
    assert t.nav.canceled and t.driver.revoked
    t.nav.state = 'succeeded'
    t.tick(pose=TARGETS['S1'])
    assert t.app.get('S1')['state'] == 'REVIEW'
    with pytest.raises(NavigationError):
        t.send('HOME')


@pytest.mark.parametrize('condition', [
    {'stopped': False}, {'no_active_goal': False}, {'no_pending_dispatch': False},
    {'raw_near_hits': 1}, {'revision': 'changed'}, {'goal_id': 'wrong'},
    {'clock_ok': False}, {'odom_gid': b'x' * 16}])
def test_last_moment_veto(t, condition):
    t.send()
    t.tick(**condition)
    assert not t.nav.sent and t.app.get('S1')['state'] == 'REVIEW'


def test_old_packet_does_not_reopen(t):
    t.start()
    t.now += .20
    t.tick()
    assert t.app.get('S1')['state'] == 'REVIEW'


@pytest.mark.parametrize('fault', [{'clock_ok': False}, {'raw_near_hits': 1},
                                    {'localized': False}, {'logistics_idle': False}])
def test_return_leg_latches_single_fault_after_arrival(t, fault):
    t.start()
    t.finish('S1')
    t.start('HOME')
    t.tick(**fault)
    assert t.driver.revoked[-1] == t.nav.goal_id
    t.tick()
    assert t.nav.canceled
    assert t.app.get('S1')['state'] == 'ARRIVED'
    assert t.app.get('HOME')['state'] == 'REVIEW'
    assert t.app.context()['current_pose'] is None
    assert len(t.nav.sent) == 2
    with pytest.raises(NavigationError):
        t.app.grant('retry', 'HOME')


def test_cancel_before_dispatch(t):
    t.send()
    t.app.cancel('S1')
    t.tick()
    assert not t.nav.sent and t.app.get('S1')['state'] == 'REVIEW'


def test_cancel_race_with_arrival(t):
    t.start()
    t.app.cancel('S1')
    t.nav.state = 'succeeded'
    t.tick(pose=TARGETS['S1'])
    t.tick(pose=TARGETS['S1'])
    assert t.nav.canceled and t.app.get('S1')['state'] == 'REVIEW'


def test_cancel_then_rest(t):
    t.start()
    t.app.cancel('S1')
    assert t.driver.revoked == [t.driver.goal]
    t.nav.state = 'canceled'
    t.tick(stopped=False)
    assert t.nav.canceled and t.app.get('S1')['state'] == 'CANCELING'
    t.quiet()
    assert t.app.get('S1')['state'] == 'CANCELED'


def test_wrong_final_pose(t):
    t.start()
    t.nav.state = 'succeeded'
    t.tick()
    t.tick()
    assert t.app.get('S1')['state'] == 'REVIEW'


def test_restart_after_s1_needs_new_pose_and_new_home_grant(tmp_path):
    path = tmp_path/'trial.db'
    t = Trial(path)
    t.start()
    t.finish('S1')
    t.app.close()
    u = Trial(path)
    try:
        assert not u.nav.sent and u.app.context()['waypoints'] == ['HOME']
        with pytest.raises(NavigationError):
            u.send('HOME')  # still reporting HOME
        u.data = replace(u.data, pose=TARGETS['S1'])
        u.tick()
        with pytest.raises(NavigationError):
            u.app.submit('HOME', 'HOME', 'v')
        u.start('HOME')
        u.finish('HOME')
        assert u.nav.sent == [TARGETS['HOME']]
    finally:
        u.app.close()
    completed = Trial(path)
    try:
        assert not completed.app.context()['waypoints']
        assert not completed.nav.sent
    finally:
        completed.app.close()


def test_expired_at_last_send_boundary(t, monkeypatch):
    send = t.nav.send

    def delayed(*args, **kwargs):
        t.now += .181
        return send(*args, **kwargs)

    monkeypatch.setattr(t.nav, 'send', delayed)
    t.send()
    t.tick()
    assert not t.nav.sent and t.driver.revoked
    assert t.app.get('S1')['state'] == 'REVIEW'


def test_lost_result_and_restart(tmp_path):
    t = Trial(tmp_path/'trip.db')
    t.start()
    t.nav.state = 'lost'
    t.tick()
    assert t.nav.canceled
    t.app.close()
    u = Trial(tmp_path/'trip.db')
    try:
        assert u.app.get('S1')['state'] == 'REVIEW'
        assert u.app.context()['current_pose'] is None
        assert not u.app.context()['waypoints']
        with pytest.raises(NavigationError):
            u.send()
        assert not u.nav.sent
    finally:
        u.app.close()


@pytest.mark.parametrize('bad', [None, b'x', bytes(16)])
def test_no_status_owner_no_dispatch(t, bad):
    t.nav.status_gid = bad
    t.send()
    t.tick()
    assert not t.nav.sent and t.driver.goal is None
    assert t.app.get('S1')['state'] == 'REVIEW'


def test_driver_rejects(t):
    t.driver.denied = True
    t.send()
    with pytest.raises(RuntimeError):
        t.tick()
    assert not t.nav.sent and t.app.get('S1')['state'] == 'REVIEW'


@pytest.mark.parametrize('change', [
    {'pose': (.3, .0, .0)}, {'pose': (0., 0., .11)}, {'pose': (-.06, 0., 0.)},
    {'stopped': False}, {'goal_id': 'other'}, {'no_pending_dispatch': False}])
def test_transient_loss_consumes_unused_grant(t, change):
    t.app.grant('test', 'S1')
    t.tick(**change)
    t.tick()
    with pytest.raises(NavigationError):
        t.app.submit('test', 'S1', 'v')
    assert not t.nav.sent


def test_driver_handoff_failure_requires_review(t):
    t.start()
    t.nav.state = 'succeeded'
    t.driver.release = lambda _: False
    t.tick()
    t.quiet(pose=TARGETS['S1'])
    assert t.app.get('S1')['state'] == 'REVIEW'


@pytest.mark.parametrize("outcome", ["succeeded", "canceled", "aborted"])
def test_one_idle_sample_cannot_end_goal(t, outcome):
    t.start()
    if outcome == "canceled":
        t.app.cancel("S1")
    t.nav.state = outcome
    t.tick(stopped=False)
    t.tick(pose=TARGETS["S1"])
    assert t.driver.goal is not None
    assert t.app.get("S1")["state"] in ("CANCELING", "NAVIGATING")
    # A child controller may start after the parent's terminal report.
    t.tick(no_pending_dispatch=False)
    assert t.app.get("S1")["state"] == "REVIEW"
    assert t.nav.sent == [TARGETS["S1"]]


def test_conflicting_terminal_is_not_reinterpreted_as_an_arrival(t):
    t.start()
    t.nav.state = "aborted"
    t.tick(stopped=False)
    t.nav.state = "succeeded"
    t.tick(pose=TARGETS["S1"])
    assert t.app.get("S1")["state"] == "REVIEW"


@pytest.mark.parametrize('fault', ['missing', 'replay', 'sender', 'goal_source', 'queued', 'travel'])
def test_bad_post_stop_data_never_frees_return_leg(t, fault):
    t.start()
    t.nav.state = 'succeeded'
    t.tick()
    t.data = replace(t.data, pose=TARGETS['S1'])
    old = odometry(t.ns())
    for i in range(305):
        if fault == 'goal_source' and i == 80:
            t.nav.status_gid = b'x' * 16
        t.tick(no_pending_dispatch=fault != 'queued' or i != 80)
        if fault == 'missing':
            continue
        msg = odometry(t.ns(), x=.03 * (i % 2) if fault == 'travel' else 0.)
        t.app.odometry(old if fault == 'replay' else msg,
                       b'x' * 16 if fault == 'sender' and i == 80 else t.data.odom_gid)
    assert t.app.get('S1')['state'] == 'REVIEW'
    assert t.driver.goal is not None
    with pytest.raises(NavigationError):
        t.send('HOME')
    assert len(t.nav.sent) == 1


def test_stop_before_terminal_does_not_count(t):
    t.start()
    t.quiet(stopped=False)
    t.nav.state = 'succeeded'
    t.tick()
    t.data = replace(t.data, pose=TARGETS['S1'])
    t.quiet(count=90)
    assert t.app.get('S1')['state'] == 'NAVIGATING'
    t.quiet(count=15)
    assert t.app.get('S1')['state'] == 'ARRIVED'


@pytest.mark.parametrize("lag_ms", [180, 210])
def test_field_rejects_old_odometry_even_with_fresh_summary(t, lag_ms):
    t.start()
    t.nav.state = 'succeeded'
    t.tick()
    for i in range(310):
        t.tick(pose=TARGETS['S1'])
        # First delayed stamp must already be newer than the terminal cutoff.
        if i >= 11:
            t.app.odometry(odometry(t.ns() - lag_ms * 1_000_000), t.data.odom_gid)
    assert t.driver.goal is not None
    assert t.app.get('S1')['state'] == 'REVIEW'


def test_cannot_request_cancel_after_arrival_result(t):
    t.start()
    t.nav.state = 'succeeded'
    t.tick()
    assert not t.app.context()['can_cancel']
    with pytest.raises(NavigationError) as error:
        t.app.cancel('S1')
    assert error.value.reason == 'cancel_unavailable'
    t.quiet(pose=TARGETS['S1'])
    assert t.app.get('S1')['state'] == 'ARRIVED'


@pytest.mark.parametrize('delay', ['poll', 'release', 'clock'])
def test_handoff_rechecks_evidence_after_blocking_calls(t, delay):
    t.start()
    t.nav.state = 'succeeded'
    t.tick()
    t.data = replace(t.data, pose=TARGETS['S1'])
    for i in range(102):
        if i == 50:
            t.now += .005  # Keep the last interval strictly above 2 s despite rounding.
        t.tick(stamp=t.now + .02 - min(i, 6) * .010)
        t.app.odometry(odometry(t.ns()), t.data.odom_gid)
    bound = t.driver.goal
    assert bound and t.app.get('S1')['state'] == 'NAVIGATING'
    release = t.driver.release

    def check(goal_id):
        if delay == 'release':
            t.now += .130
        elif delay == 'clock':
            t.stamp_shift += 200_000_000
        return release(goal_id)

    def poll():
        if delay == 'poll':
            t.now += .130
        return 'succeeded'

    t.nav.poll, t.driver.release = poll, check
    # 60 ms old observation before the call, 190 ms after. Odom is still fresh.
    t.tick(stamp=t.now + .02 - .060)
    if delay == 'poll':
        assert t.driver.goal == bound
    assert t.app.get('S1')['state'] == 'REVIEW'
    with pytest.raises(NavigationError):
        t.send('HOME')


@pytest.mark.parametrize('missing', [b'', bytes(16), b'o' * 15, 'wrong type'])
def test_no_grant_without_identifiable_odometry(t, missing):
    t.tick(odom_gid=missing)
    with pytest.raises(NavigationError):
        t.send()
    assert not t.nav.sent


def test_new_odom_owner_while_awaiting_submission_invalidates_grant(t):
    t.app.grant('S1', 'S1')
    t.app.odometry(odometry(t.ns()), b'x' * 16)
    with pytest.raises(NavigationError):
        t.app.submit('S1', 'S1', 'v')
    assert not t.nav.sent


def test_halted_tick_retries_failed_stop_without_unlock(t):
    t.start()
    cancel = t.nav.cancel

    def fail_once():
        t.nav.cancel = cancel
        raise RuntimeError('transport unavailable')

    t.nav.cancel = fail_once
    with pytest.raises(RuntimeError):
        t.app.odometry(odometry(t.ns()), b'x' * 16)
    assert t.driver.revoked and not t.nav.canceled
    assert t.app.get('S1')['state'] == 'REVIEW'
    t.tick()
    assert t.nav.canceled and t.nav.sent == [TARGETS['S1']]
    assert t.app.get('S1')['state'] == 'REVIEW'


FIVE = dict(TARGETS, S2=(0., .65, 1.), G1=(-.6, .4, -.7), G2=(.1, -.5, -.9))


@pytest.mark.parametrize('target', ['S1', 'S2', 'G1', 'G2'])
def test_one_approved_destination_and_restart_return(tmp_path, target):
    db = tmp_path/'five.db'
    t = Trial(db, FIVE)
    try:
        assert t.app.context()['waypoints'] == ['S1', 'S2', 'G1', 'G2']
        t.app.grant(target, target)
        assert t.app.context()['waypoints'] == [target]
        other = 'S1' if target != 'S1' else 'G2'
        with pytest.raises(NavigationError):
            t.app.submit(target, other, 'v')
        t.start(target)
        assert t.app.context()['waypoints'] == []
        t.finish(target)
        assert t.nav.sent == [FIVE[target]]
        assert t.app.context()['waypoints'] == ['HOME']
        with pytest.raises(NavigationError):
            t.send(other)
    finally:
        t.app.close()
    u = Trial(db, FIVE)
    try:
        u.tick(pose=FIVE[other])
        with pytest.raises(NavigationError):
            u.send('HOME')
        u.data = replace(u.data, pose=FIVE[target])
        u.tick()
        assert u.app.submit(target, target, 'v')['state'] == 'ARRIVED'
        assert not u.nav.sent
        u.start('HOME')
        u.finish('HOME')
        assert u.nav.sent == [FIVE['HOME']]
        assert u.app.context()['waypoints'] == []
    finally:
        u.app.close()


@pytest.mark.parametrize('point', [
    (0., .91, 0.), (0., .16, 1.), (.85, .15, 0.), (.4, .4, 4.),
])
def test_all_stops_must_be_distinct_and_in_budget(tmp_path, point):
    path = tmp_path/'invalid.db'
    with pytest.raises(ValueError):
        Trial(path, dict(FIVE, G2=point))
    assert not path.exists()


def test_distance_checked_against_permitted_leg_only(tmp_path):
    t = Trial(tmp_path/'choice.db', FIVE)
    try:
        t.tick(pose=(-.07, 0., 0.))
        with pytest.raises(NavigationError):
            t.send('S1')
        t.start('G2')
        t.nav.state = 'lost'
        t.tick()
        assert t.app.get('G2')['state'] == 'REVIEW'
        assert not t.app.context()['waypoints']
    finally:
        t.app.close()


@pytest.mark.parametrize('outcome,state', [('canceled', 'CANCELED'), ('aborted', 'FAILED'),
                                            ('rejected', 'FAILED')])
@pytest.mark.parametrize('leg', ['G1', 'HOME'])
def test_restart_after_failed_leg_cannot_offer_new_destination(tmp_path, outcome, state, leg):
    db = tmp_path / 'stopped.db'
    t = Trial(db, FIVE)
    try:
        if leg == 'HOME':
            t.start('G1')
            t.finish('G1')
        if outcome == 'rejected':
            t.send(leg)
            t.tick()
        else:
            t.start(leg)
        if outcome == 'canceled':
            t.app.cancel(leg)
        t.nav.state = outcome
        t.tick()
        t.quiet()
        receipt = t.app.get(leg)
        assert receipt['state'] == state
        assert t.app.context()['waypoints'] == []
    finally:
        t.app.close()

    # A fresh, otherwise valid HOME observation cannot reopen a failed trial.
    u = Trial(db, FIVE)
    try:
        assert u.app.submit(leg, leg, 'v') == receipt
        assert not u.app.context()['ready']
        assert u.app.context()['waypoints'] == []
        with pytest.raises(NavigationError, match='not_ready'):
            u.app.grant('new', 'G2')
        u.tick()
        assert not u.nav.sent
    finally:
        u.app.close()

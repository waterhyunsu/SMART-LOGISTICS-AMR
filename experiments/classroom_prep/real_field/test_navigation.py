"""Local tests. No ROS node or link to actual hardware."""
from dataclasses import replace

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


class Trial:
    def __init__(self, path):
        self.driver = FakeDriver()
        self.nav = Transport()
        self.now = 10.0
        self.data = Observation(
            stamp=self.now, revision='v', pose=TARGETS['HOME'], voltage=11.8,
            raw_near_hits=0, hw_ready=True, clearance=True, localized=True,
            navigation_ready=True, continuous_ready=True, brake_verified=True,
            comm_loss_verified=True, supervised=True, logistics_idle=True,
            stopped=True, no_active_goal=True, no_pending_dispatch=True, clock_ok=True)
        self.app = FieldNavigation(path, 'v', TARGETS, self.nav, self.driver,
                                   clock=lambda: self.now, bench=True)
        self.tick()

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
        self.data = replace(self.data, pose=TARGETS[dest])
        self.tick()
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
    {'clock_ok': False}])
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
    t.tick()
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
    t.tick(pose=TARGETS['S1'])
    assert t.app.get('S1')['state'] == 'REVIEW'

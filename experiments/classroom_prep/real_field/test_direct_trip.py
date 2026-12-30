"""In-memory AMCL, Jazzy messages and local socketpairs. No drive hardware."""
import math
from types import SimpleNamespace

import pytest

from . import direct_trip as trip
from . import field_runtime as runtime
from .field_clearance import SweptClearance
from .test_device_watchdog import link, GOAL, PLAN
from .test_field_runtime import GRID, PLANNER, Stand, SOURCES
from .test_field_inputs import grid, path, wire
from .test_near_trip import archive


def raw_grid():
    msg = grid()
    msg.info.width = msg.info.height = 80
    msg.info.origin.position.x = msg.info.origin.position.y = -2.
    msg.info.origin.orientation.w = 1.
    msg.data = [0]*6400
    return wire(msg)


def capture(archive, *, age=0, gid=b'a'*16, variance=.001, start=4_900_000_000):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    samples = []
    for sec in range(5, 10):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp.sec = sec
        m.pose.covariance[0] = variance
        samples.append((m, gid))
    return trip.F75Pair.capture(archive[0], raw_grid(), (0., 0., 0.), samples,
                                amcl_gid=b'a'*16, started_ns=start,
                                now_ns=9_001_000_000+age, radius_m=.22)


def test_home_frozen_for_both_legs(archive):
    pair = capture(archive)
    points = pair.load(pair.revision)
    assert points['HOME'] == (0., 0., 0.)
    assert points['F75'][:2] == (.75, 0.)
    assert abs(points['F75'][2]) == pytest.approx(math.pi)
    with pytest.raises(ValueError):
        SweptClearance(pair, pair.revision, radius_m=.01, clock=lambda: 9.)
    archive[0].with_name('m.pgm').write_bytes(b'P5\n80 80\n255\n'+bytes([0])*6400)
    with pytest.raises(ValueError):
        pair.load(pair.revision)


@pytest.mark.parametrize('kw', [dict(age=1_000_000_000), dict(age=-5_000_000),
                                dict(gid=b'y'*16), dict(variance=.5), dict(start=8_000_000_000)])
def test_untrusted_home(archive, kw):
    with pytest.raises(ValueError):
        capture(archive, **kw)


def test_no_http_direct_nav2_only(archive, monkeypatch, tmp_path):
    from . import test_field_runtime as rig
    r = Stand()
    files = capture(archive)
    r.revision = files.revision
    monkeypatch.setattr(runtime, 'time', SimpleNamespace(monotonic_ns=r.ns, time_ns=r.ns))
    monkeypatch.setattr(runtime, 'Nav2Transport', lambda *a: r.nav)
    from . import server
    monkeypatch.setattr(server, 'serve', lambda *a, **kw: pytest.fail('unexpected server'))
    monkeypatch.setattr(rig, 'grid', raw_grid)
    with runtime.control_session(
            r.node, r, files, r.revision, directory=tmp_path, radius_m=.22,
            sensor_gids=SOURCES, grid_gid=GRID, planner_gid=PLANNER) as (r.live, direct):
        # A competing SQLite lock must not stall the 100 ms supervisory path.
        import sqlite3
        from contextlib import closing
        ledger = r.live.owner._ledger
        with closing(sqlite3.connect(tmp_path/'owner.db')) as blocker:
            blocker.execute('BEGIN EXCLUSIVE')
            with pytest.raises(sqlite3.OperationalError, match='locked'):
                ledger.logistics_claim()
        assert ledger._db.execute('PRAGMA busy_timeout').fetchone()[0] == 0
        assert ledger.logistics_claim() is None
        r.update()
        r.live.step(r.obs)
        with pytest.raises(ValueError):
            direct.request('HOME')
        proposal = direct.request('F75')
        with pytest.raises(ValueError):
            direct.request('F75')
        msg = r.stamp(path())
        for p in msg.poses:
            r.stamp(p)
        msg.poses[-1].pose.position.x = .75
        receipt = r.live.approve(proposal, msg, PLANNER)
        assert direct.pending() is None
        assert receipt['waypoint_id'] == 'F75'
        r.goal = receipt['goal_uuid']
        r.update()
        r.issue()
        assert r.nav.goal_id == r.goal
        with pytest.raises(ValueError):
            direct.request('HOME')
        assert r.bound.leg.planned_m == pytest.approx(.75)


def test_motor_once_on_fresh_stopped_feedback(link):
    link.bind()
    link.prepare()
    assert link.port.pending_motor() is None
    link.live()
    for wire in (2, 3):
        assert link.observe()
        link.reply(wire, prompt=wire == 3)
        assert link.port.exchange(link.beat(wire+1))
        link.c.recv(512)
        assert not link.receive('tick', wire)
    assert link.port.pending_motor() == (GOAL, PLAN)
    assert link.port.approve_motor(GOAL, PLAN)
    assert link.port.pending_motor() is None
    assert link.observe()
    link.reply(4)
    assert link.port.exchange(link.beat(5))
    assert link.receive('tick', 4) > 0
    assert link.port.pending_motor() is None


def test_old_tick_without_explicit_prompt_never_opens_console(link):
    link.bind()
    link.prepare()
    link.live()
    for wire in (2, 3, 4):
        assert link.observe()
        link.reply(wire)
        assert link.port.exchange(link.beat(wire+1))
        link.c.recv(512)
        assert not link.receive('tick', wire)
        assert link.port.pending_motor() is None


def test_terminal_drops_queued_confirmation_and_requires_matching_prompt():
    import os
    import pty
    from .direct_owner import Terminal

    master, slave = pty.openpty()
    try:
        with Terminal(os.ttyname(slave)) as console:
            os.write(master, b'F75\n')
            assert not console.confirm('F75', '경로')
            os.write(master, b'F75\n')
            assert console.confirm('F75', '경로')
            os.write(master, b'F75\n')
            assert not console.confirm('M7', '모터')
            os.write(master, b'F75\n')
            with pytest.raises(ValueError):
                console.confirm('M7', '모터')
    finally:
        os.close(slave)
        os.close(master)


def test_operator_needs_new_board_prompt_for_each_goal():
    from unittest.mock import Mock
    from .direct_owner import Operator

    r, console, terminal = Mock(), Mock(), Mock()
    operator = Operator(r, console, terminal, 'F75')
    r.poll_plan.return_value = (((0., 0.), (.75, 0.)), 10.)
    terminal.confirm.side_effect = [False, True, False, True]
    r.poll_recheck.return_value = {'goal_uuid': GOAL}
    r.owner.get.return_value = {'state': 'ACCEPTED'}
    r.pending_motor.return_value = None
    r.approve_motor.return_value = True
    for _ in range(6):
        assert operator.poll() is None
    r.approve_after_recheck.assert_called_once_with(console.request.return_value)
    r.approve_motor.assert_not_called()
    r.pending_motor.return_value = GOAL, PLAN
    assert operator.poll() is None
    r.approve_motor.assert_not_called()
    assert operator.poll() is None
    assert operator.poll() is None
    r.approve_motor.assert_called_once_with(GOAL, PLAN)
    r.owner.get.return_value = {'state': 'ARRIVED'}
    assert operator.poll() is None
    r.owner.reservation.return_value = None
    assert operator.poll() == GOAL
    console.request.assert_called_once_with('F75')


@pytest.mark.parametrize('options', [{}, {'wifi_clock': True}])
def test_no_automatic_approval_on_reconnect(options):
    from unittest.mock import Mock
    from .direct_owner import Operator, run_leg

    with pytest.raises(ValueError, match='brake_unverified'):
        run_leg(None, None, None, 'HOME', directory=None, drive=None, evidence=None,
                peer_gids=None, pose_gid=None, grid_gid=None, planner_gid=None,
                planner_status_gid=None, echo_gid=None, read_frame=None, **options)
    r, console, terminal = Mock(), Mock(), Mock()
    operator = Operator(r, console, terminal, 'HOME')
    operator.proposal = Mock()
    operator.receipt = {'goal_uuid': GOAL}
    r.owner.get.return_value = {'state': 'ACCEPTED'}
    terminal.confirm.return_value = False
    r.pending_motor.return_value = GOAL, PLAN
    operator.poll()
    r.pending_motor.return_value = None
    with pytest.raises(ValueError, match='expired'):
        operator.poll()
    r.approve_motor.assert_not_called()


def test_direct_split_turn_and_return_across_two_owners(archive, monkeypatch, tmp_path):
    """Use the same ledger across two serialized, simulated writer lifetimes."""
    from . import test_field_runtime as rig
    pair = capture(archive)
    monkeypatch.setattr(rig, 'grid', raw_grid)
    goals = set()
    for returning in (False, True):
        r = Stand()
        r.revision = pair.revision
        monkeypatch.setattr(runtime, 'time', SimpleNamespace(monotonic_ns=r.ns, time_ns=r.ns))
        monkeypatch.setattr(runtime, 'Nav2Transport', lambda *a: r.nav)
        start, end = (.75, 0.) if returning else (0., .75)
        yaw = math.pi if returning else 0.
        target = 'HOME' if returning else 'F75'
        with runtime.control_session(
                r.node, r, pair, r.revision, directory=tmp_path, radius_m=.22,
                sensor_gids=SOURCES, grid_gid=GRID, planner_gid=PLANNER) as (r.live, direct):
            r.update(x=start, yaw=yaw)
            r.live.step(r.obs)
            assert not r.live.owner.can_plan('F75' if returning else 'HOME')
            r.proposal = direct.request(target)
            msg = r.stamp(path())
            for p, x in zip(msg.poses, (start, end)):
                r.stamp(p)
                p.pose.position.x = x
            receipt = r.live.approve(r.proposal, msg, PLANNER)
            r.goal = receipt['goal_uuid']
            goals.add(r.goal)
            r.update(x=start, yaw=yaw)
            r.issue()
            assert r.nav.goal_id == r.goal
            r.nav.state = 'active'
            for step in range(500):
                r.update(x=start + (end-start)*step/500, yaw=yaw)
                r.issue(.03)
            for step in range(629):
                r.update(x=end, yaw=math.remainder(yaw+.005*step, math.tau))
                r.issue(0., .10)
            r.nav.state = 'succeeded'
            r.update(x=end, yaw=math.pi-yaw)
            r.issue()
            for _ in range(50):
                if r.state() == 'ARRIVED':
                    break
                r.update(x=end, yaw=math.pi-yaw)
                r.live.step(r.obs)
            assert r.released and r.state() == 'ARRIVED'
    assert len(goals) == 2


def test_refuse_changed_host_before_running_any_code(tmp_path):
    from hashlib import sha256
    from .field_runtime import checked_image

    binary = tmp_path/'field_owner'
    binary.write_bytes(b'original')
    binary.chmod(0o700)
    expected = sha256(b'original').hexdigest()
    with checked_image(binary, expected) as image:
        assert image.seek(0) == 0
        assert image.read() == b'original'
    binary.write_bytes(b'replaced')
    with pytest.raises(ValueError, match='digest'):
        with checked_image(binary, expected):
            pytest.fail('bad host accepted')


def test_runtime_rejects_unprompted_direct_approval():
    from unittest.mock import Mock
    r = object.__new__(runtime.FieldRuntime)
    r.owner = Mock()
    r.owner.reservation.return_value = SimpleNamespace(goal_uuid=GOAL, command_id='c')
    r._permit = ('c', PLAN, 0, ())
    r._device = Mock()
    r._device.pending_motor.return_value = None
    r._console = trip.DirectLeg(r.owner, 'v1')
    with pytest.raises(ValueError, match='held'):
        r.approve_motor(GOAL, PLAN)
    r._device.approve_motor.assert_not_called()


def test_post_relay_matches_reviewed_files(tmp_path):
    from dataclasses import replace
    from hashlib import sha256
    from pathlib import Path
    from .direct_owner import _post_relay
    from .stop_policy import DriveConfig

    drive = DriveConfig('test', '1'*64, '2'*64, '3'*64)
    files = tmp_path/'post_scan', tmp_path/'profile'
    for path in files:
        path.write_bytes(path.name.encode())
        path.chmod(0o600)
    with _post_relay(drive, None) as value:
        assert value is None
    with pytest.raises(ValueError, match='unreviewed'):
        with _post_relay(drive, files):
            pytest.fail()
    reviewed = replace(drive, post_filter_sha256=sha256(files[0].read_bytes()).hexdigest(),
                       body_profile_sha256=sha256(files[1].read_bytes()).hexdigest())
    with pytest.raises(ValueError, match='missing reviewed'):
        with _post_relay(reviewed, None):
            pytest.fail()
    with _post_relay(reviewed, files) as fds:
        assert [Path(f'/proc/self/fd/{fd}').read_bytes() for fd in fds] == [b'post_scan', b'profile']
    files[1].write_bytes(b'changed')
    with pytest.raises(ValueError, match='digest mismatch'):
        with _post_relay(reviewed, files):
            pytest.fail()


@pytest.mark.parametrize('cleared_before_result', [False, True])
def test_shadow_only_allows_locked_preview_never_grant(archive, monkeypatch, tmp_path,
                                                       cleared_before_result):
    from dataclasses import replace
    from unittest.mock import Mock
    from . import test_field_runtime as rig
    from .direct_owner import Operator
    from .navigation import NavigationError

    pair = capture(archive)
    r = Stand()
    r.revision = pair.revision
    monkeypatch.setattr(runtime, 'time', SimpleNamespace(monotonic_ns=r.ns, time_ns=r.ns))
    monkeypatch.setattr(runtime, 'Nav2Transport', lambda *a: r.nav)
    monkeypatch.setattr(rig, 'grid', raw_grid)
    with runtime.control_session(
            r.node, r, pair, r.revision, directory=tmp_path, radius_m=.22,
            sensor_gids=SOURCES, grid_gid=GRID, planner_gid=PLANNER) as (r.live, direct):
        owner = r.live.owner
        terminal = Mock()
        operator = Operator(r.live, direct, terminal, 'F75')
        planner = r.live._planner = Mock()
        for veto in (dict(supervised=False), dict(no_active_goal=False),
                     dict(raw_near_hits=1), dict(stopped=False), dict(brake_verified=None),
                     dict(localized=False), dict(comm_loss_verified=False), dict(voltage=11.19)):
            r.update()
            r.live.step(replace(r.obs, clearance=False, **veto))
            assert not owner.can_preview('F75')
        r.update()
        r.live.step(replace(r.obs, clearance=False))
        assert owner.can_preview('F75') and not owner.can_preview('HOME')
        assert not owner.can_plan('F75') and not owner.context()['ready']
        operator.poll()
        planner.begin.assert_called_once()
        proposal = direct.pending()
        msg = r.stamp(path())
        for point, x in zip(msg.poses, (0., .75)):
            r.stamp(point)
            point.pose.position.x = x
        planner.poll.return_value = SimpleNamespace(proposal=proposal, path=msg)
        with pytest.raises(NavigationError):
            owner.grant(proposal.command_id, 'F75')
        if cleared_before_result:
            r.update()
            r.live.step(r.obs)
            assert owner.can_plan('F75')
        with pytest.raises(RuntimeError, match='0.75'):
            operator.poll()
        terminal.confirm.assert_not_called()
        r.update()
        r.live.step(r.obs)
        assert not owner.can_plan('F75')
        with pytest.raises(ValueError):
            r.live.approve_after_recheck(proposal)
        with pytest.raises(ValueError):
            r.live.approve(proposal)
        assert not r.nav.sent and owner.reservation() is None
        planner.recheck.assert_not_called()

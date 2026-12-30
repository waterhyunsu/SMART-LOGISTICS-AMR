"""Two private socketpairs with a scripted peer. No hardware or ROS graph."""
from dataclasses import replace
import socket
import time

import pytest

from mission_manager.navigation_commands import MockGoal
from .budget_bench import LegBudget, estimate
from .device_watchdog import DeviceWatchdog
from .planned_driver import Binding, Heartbeat
from .test_navigation import initial_observation


GOAL, PLAN = '01'*16, '02'*16
TICKET = MockGoal('cmd', 'navigation-cmd', 'cmd', 1, 'S1', 'attempt', GOAL, 'map_1')


class Session:
    def __init__(self, *, direct=False, onboard=False):
        control, self.c = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        proof, self.p = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.c.settimeout(.2)
        self.p.settimeout(.2)
        self.port = DeviceWatchdog(control, proof, direct=direct, onboard=onboard)
        self.binding = Binding(LegBudget(GOAL, PLAN, 'map_1', .75, *estimate(.75),
                                         time.monotonic()), b'g'*16)

    def observe(self, *, goal=GOAL, **kw):
        obs = initial_observation(time.monotonic(), 'map_1', (0., 0., 0.))
        self.obs = replace(obs, goal_id=goal, **kw)
        return self.port.observe(self.obs, TICKET)

    def receive(self, phase, wire):
        packet = self.p.recv(512).decode().split()
        assert packet[:-1] == ['proof', GOAL, PLAN, phase, str(wire),
                               str(round(self.obs.stamp*1e9))]
        return int(packet[-1])

    def beat(self, seq, issued=(0., 0.)):
        return Heartbeat(self.binding, seq, time.monotonic(), .75, issued)

    def reply(self, wire, *, confirmed=False, read=None, prompt=False):
        now = time.monotonic_ns()
        read = read or now
        state, zero = ('confirmed', read-1) if confirmed else ('pending', 0)
        ack = f' {now} 0 0' if self.port._live or wire <= self.port._seq else ''
        if prompt:
            ack += ' armed_input'
        self.c.send(f'{state} {wire} {zero} {read} {now}{ack}'.encode())

    def bind(self):
        assert self.observe(goal=None)
        self.c.send(b'bound REAL')
        assert self.port.bind(self.binding)
        assert self.c.recv(512).decode().split()[:3] == ['bind', 'REAL', GOAL]
        assert not self.receive('bind', 0)

    def prepare(self, seq=1):
        self.reply(seq)
        report = self.port.preflight(self.beat(seq))
        assert report.seq == seq and report.state == 'pending'
        assert self.c.recv(512) == f'preflight {seq}'.encode()
        assert not self.receive('preflight', seq)
        return report

    def live(self, seq=2):
        assert self.observe()
        self.reply(1)
        assert self.port.exchange(self.beat(seq)).seq == seq
        assert self.c.recv(512).startswith(b'tick 1 ')
        assert not self.receive('tick', 1)

    def closed(self):
        assert self.c.recv(512) == self.p.recv(512) == b''


@pytest.fixture
def link():
    obj = Session()
    try:
        yield obj
    finally:
        obj.port.close()
        obj.c.close()
        obj.p.close()


def test_proof_lifecycle_and_sequences(link):
    p = link.port
    assert p.mode == 'REAL' and p.requires_executing
    link.bind()
    link.prepare()
    assert link.observe()
    link.prepare(2)
    link.live(3)
    grant_before = time.monotonic_ns()
    assert p.approve_motor(GOAL, PLAN)
    grant_after = time.monotonic_ns()
    for seq in (4, 5):
        assert link.observe()
        link.reply(seq-2)
        assert p.exchange(link.beat(seq)).seq == seq
        assert link.c.recv(512).startswith(f'tick {seq-2} '.encode())
        grant = link.receive('tick', seq-2)
        if seq == 4:
            assert grant_before <= grant <= grant_after
        else:
            assert grant == 0
    p.revoke(GOAL)
    assert link.c.recv(512) == b'revoke'
    assert link.observe(goal=None)
    link.reply(4, confirmed=True)
    assert p.stopped(link.binding, 6).state == 'confirmed'
    assert link.c.recv(512) == b'stop 4'
    assert not link.receive('stop', 4)
    link.c.send(b'released')
    assert p.release(link.binding)
    assert link.c.recv(512) == b'release 4'
    assert not link.receive('release', 4)
    link.closed()


@pytest.mark.parametrize('flags', [
    {'brake_verified': False}, {'clearance': False}, {'clock_ok': False},
    {'comm_loss_verified': False}, {'raw_near_hits': 1}, {'supervised': False},
    {'revision': 'other'}, {'localized': False}, {'goal': PLAN}, {'stopped': 1},
    {'stamp': float('nan')}, {'stamp': float('inf')},
])
def test_invalid_observation_retires_endpoints(link, flags):
    assert not link.observe(**flags)
    link.closed()


@pytest.mark.parametrize('fault', ['stale', 'preflight_motion', 'no_live', 'early_grant',
                                   'bad_sequence', 'no_goal', 'replay', 'no_grant',
                                   'wrong_plan', 'duplicate', 'changed_owner', 'expired_grant'])
def test_no_approval_shortcuts(link, fault):
    p = link.port
    link.bind()
    if fault == 'preflight_motion':
        assert not p.preflight(link.beat(1, (.03, 0.)))
    elif fault == 'early_grant':
        assert not p.approve_motor(GOAL, PLAN)
    elif fault == 'stale':
        assert not link.observe(stamp=time.monotonic()-.1)
    else:
        link.prepare()
        if fault == 'no_live':
            assert not p.release(link.binding)
        elif fault == 'replay':
            assert not p.exchange(link.beat(2))
        elif fault == 'bad_sequence':
            assert link.observe()
            assert not p.exchange(link.beat(3))
        else:
            link.live()
            if fault == 'wrong_plan':
                assert not p.approve_motor(GOAL, GOAL)
            if fault == 'duplicate':
                assert p.approve_motor(GOAL, PLAN)
                assert not p.approve_motor(GOAL, PLAN)
            if fault == 'changed_owner':
                assert not link.observe(odom_gid=b'x'*16)
            if fault == 'no_goal':
                assert not link.observe(goal=None)
            if fault == 'no_grant':
                assert link.observe()
                assert not p.exchange(link.beat(3, (.01, 0.)))
            if fault == 'expired_grant':
                assert p.approve_motor(GOAL, PLAN)
                p._grant_ns -= 100_000_000
                assert link.observe()
                assert not p.exchange(link.beat(3))
    link.closed()


def test_stale_reply_crossing_preflight_boundary(link):
    link.bind()
    read = link.prepare().read_ns
    assert link.observe()
    link.reply(1, read=read)
    assert link.port.exchange(link.beat(2)) is None
    assert link.c.recv(512).startswith(b'tick 1 ')
    assert not link.receive('tick', 1)
    link.closed()


def test_independent_channel_required():
    channel, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with channel, peer, channel.dup() as duplicate, pytest.raises(ValueError):
        DeviceWatchdog(channel, duplicate)


def test_fresh_equal_stamp_needs_an_independent_observation_per_tick(link):
    link.bind()
    link.prepare()
    link.live()
    stamp = link.obs.stamp
    assert link.observe(stamp=stamp)
    link.reply(2)
    assert link.port.exchange(link.beat(3)).seq == 3
    assert link.c.recv(512).startswith(b'tick 2 ')
    assert not link.receive('tick', 2)
    assert link.obs.stamp == stamp
    assert link.port.exchange(link.beat(4)) is None
    link.closed()


def test_missing_proof_channel_ends_control(link):
    link.bind()
    link.prepare()
    assert link.observe()
    link.p.close()
    assert link.port.exchange(link.beat(2)) is None
    assert link.c.recv(512) == b''


def test_mismatched_ticket_does_not_release_old_goal(link):
    link.bind()
    link.prepare()
    assert not link.port.observe(link.obs, replace(TICKET, command_id='next'))
    link.closed()


def test_observation_must_still_be_current_at_send(monkeypatch, link):
    from . import device_watchdog
    from types import SimpleNamespace
    link.bind()
    stale = round(link.obs.stamp*1e9) + 100_000_000
    monkeypatch.setattr(device_watchdog, 'time', SimpleNamespace(monotonic_ns=lambda: stale))
    assert link.port.preflight(replace(link.beat(1), stamp=stale/1e9)) is None
    link.closed()


@pytest.mark.parametrize('issued', [(False, 0.), (0., float('nan')), (0.,), (0., .11)])
def test_malformed_issued_motion_fails_before_any_wire_message(link, issued):
    link.bind()
    assert link.port.preflight(link.beat(1, issued)) is None
    link.closed()


@pytest.mark.parametrize('extra', ['', ' 0 0 0', ' {t} 1 0', ' {t} -1 0', ' {t} 0 11'])
def test_writer_needs_current_ack_and_grant(link, extra):
    link.bind()
    link.prepare()
    assert link.observe()
    t = time.monotonic_ns()
    link.c.send((f'pending 1 0 {t} {t}' + extra.format(t=t)).encode())
    assert link.port.exchange(link.beat(2)) is None
    with pytest.raises(ValueError):
        link.port.output()


@pytest.mark.parametrize('bad', ['gid', 'sequence', 'truncated', 'topic', 'oversized', 'peer'])
def test_malformed_sensor_packets_close_both_links(link, bad):
    pytest.importorskip('sensor_msgs.msg')
    def never(*args):
        pytest.fail('unexpected sensor')
    assert not link.port.receive_sensor(never)
    assert link.c.recv(64) == b'sensors'
    if bad == 'peer':
        link.p.close()
    else:
        key = b'/cmd_vel' if bad == 'topic' else b'/scan'
        gid = bytes(16) if bad == 'gid' else b'g'*16
        seq = (0 if bad == 'sequence' else 1).to_bytes(8, 'little')
        size = {'truncated': 0, 'oversized': 18000}.get(bad, 4)
        link.p.send(key + b'\0' + gid + seq + bytes(size))
    with pytest.raises(ValueError):
        link.port.receive_sensor(never)
    assert link.c.recv(64) == b''


@pytest.fixture
def dual(monkeypatch, request):
    from types import SimpleNamespace
    from . import device_watchdog
    now = [2_000_000_000]
    monkeypatch.setattr(device_watchdog, 'time', SimpleNamespace(monotonic_ns=lambda: now[0]))
    obj = Session(direct=True, onboard=getattr(request, 'param', False))
    try:
        yield obj, now
    finally:
        obj.port.close()
        obj.c.close()
        obj.p.close()


@pytest.mark.parametrize('source,decision,valid', [
    (120, 35, True), (179, 99, True), (180, 13, False), (105, 100, False),
    (60, 61, False), (35, -1, False), (0, None, False)])
def test_direct_source_and_wheel_deadlines(dual, source, decision, valid):
    obj, now = dual
    obs = initial_observation((now[0]-source*10**6)/1e9, 'map_1', (0., 0., 0.))
    wheel = now[0]-decision*10**6 if decision is not None else None
    assert bool(obj.port.observe(obs, TICKET, wheel_ns=wheel)) is valid
    if valid:
        assert obj.port._proof(obj.binding, 'bind', 0)
        assert obj.p.recv(512).decode().split()[-3:] == [
            str(now[0]-source*10**6), '0', str(wheel)]
    else:
        obj.closed()


@pytest.mark.parametrize('elapsed', [0, 20, 80])
def test_direct_evidence_cannot_reuse_wheels_or_revive_expired_source(dual, elapsed):
    obj, now = dual
    obs = initial_observation(1.840, 'map_1', (0., 0., 0.))
    assert obj.port.observe(obs, TICKET, wheel_ns=1_990_000_000)
    now[0] += elapsed*10**6
    assert not obj.port.observe(replace(obs, stamp=1.97), TICKET,
                                wheel_ns=now[0]-10_000_000)
    obj.closed()


def test_direct_proof_charges_original_age_even_with_a_fresh_wheel(dual):
    obj, now = dual
    obs = initial_observation(1.850, 'map_1', (0., 0., 0.))
    assert obj.port.observe(obs, TICKET, wheel_ns=1_975_000_000)
    now[0] += 30_000_000
    assert not obj.port._proof(obj.binding, 'bind', 0)
    obj.closed()


@pytest.mark.parametrize('dual', [True], indirect=True)
@pytest.mark.parametrize('age', [None, 100, -1, 95])
def test_onboard_requires_independent_lifecycle_clock(dual, age):
    obj, now = dual
    obs = initial_observation(1.88, 'map_1', (0., 0., 0.))
    start = None if age is None else now[0]-age*10**6
    allowed = obj.port.observe(obs, TICKET, wheel_ns=1_990_000_000, lifecycle_ns=start)
    if age == 95:
        assert allowed and obj.port._proof(obj.binding, 'bind', 0)
        assert obj.p.recv(512).decode().split()[-2:] == ['1990000000', str(start)]
        assert obj.port.observe(obs, TICKET, wheel_ns=1_995_000_000, lifecycle_ns=start)
        now[0] += 5_000_000
        assert not obj.port._proof(obj.binding, 'preflight', 1)
    else:
        assert not allowed
    obj.closed()

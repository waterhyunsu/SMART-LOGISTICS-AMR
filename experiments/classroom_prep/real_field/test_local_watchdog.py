"""Extended REAL receipts over private socket pairs. No device or ROS graph."""
import time

import pytest

from .field_clearance import SweptClearance
from .planned_driver import PlannedDriver
from .test_destinations import packet
from .test_device_watchdog import GOAL, PLAN, Session


@pytest.fixture
def link():
    session = Session()
    try:
        yield session
    finally:
        session.port.close()
        session.c.close()
        session.p.close()


def motion(link):
    link.bind()
    link.prepare()
    link.live()
    assert link.port.approve_motor(GOAL, PLAN)
    assert link.observe()
    link.reply(2)
    assert link.port.exchange(link.beat(3)).state == 'pending'
    assert link.c.recv(512).startswith(b'tick 2 ') and link.receive('tick', 2)
    assert link.observe()
    t = time.monotonic_ns()
    link.c.send(f'pending 3 0 {t} {t} {t} 3 0'.encode())
    report = link.port.exchange(link.beat(4))
    assert link.c.recv(512).startswith(b'tick 3 ') and not link.receive('tick', 3)
    assert link.port.output()[1] == (.03, 0.)
    return report


def transition(link, *, state='stopping', offset=0, x=0):
    assert link.observe()
    t = time.monotonic_ns()
    link.c.send(f'{state} 4 {t+offset} {t} {t} {t} {x} 0'.encode())
    report = link.port.exchange(link.beat(5, (.03, 0.)))
    assert link.c.recv(512).startswith(b'tick 4 ') and not link.receive('tick', 4)
    return report


def test_first_zero_keeps_receipt_through_revoke(link, tmp_path):
    sweep = SweptClearance(*packet(tmp_path/'files'), radius_m=.05, clock=time.monotonic)
    driver = PlannedDriver(link.port, sweep, clock=time.monotonic)
    driver._feedback = motion(link)
    driver._live = driver.moving = True
    driver._binding, driver._seq = link.binding, 5
    first = transition(link)
    assert driver._accept(first, stopping=False)
    assert first.state == 'stopping' and first.zero_ack_ns == first.checked_ns
    assert link.port.output()[1] == (0., 0.)
    assert not link.port.pending_motor()
    driver.revoke(GOAL)
    assert link.c.recv(512) == b'revoke'
    assert link.observe(goal=None)
    t = time.monotonic_ns()
    link.c.send(f'pending 5 {first.zero_ack_ns} {t} {t} {t} 0 0'.encode())
    assert driver.observe_stop()
    assert link.c.recv(512) == b'stop 5' and not link.receive('stop', 5)
    assert driver._feedback.zero_ack_ns == first.zero_ack_ns
    assert not driver.release(GOAL)  # still no confirmed wheel evidence


@pytest.mark.parametrize('scenario', [
    'no_motion', 'unmarked', 'wrong_zero', 'moving', 'resume', 'new_zero', 'post_motion'])
def test_unexpected_stop_or_restart_closes_both_channels(link, scenario):
    if scenario == 'no_motion':
        link.bind()
        link.prepare()
        link.live()
        assert link.port.approve_motor(GOAL, PLAN) and link.observe()
        t = time.monotonic_ns()
        link.c.send(f'stopping 2 {t} {t} {t} {t} 0 0'.encode())
        assert link.port.exchange(link.beat(3)) is None
        assert link.c.recv(512).startswith(b'tick 2 ') and link.receive('tick', 2)
    else:
        motion(link)
        first = transition(link, state='pending' if scenario == 'unmarked' else 'stopping',
                           offset=-1 if scenario == 'wrong_zero' else 0,
                           x=1 if scenario == 'moving' else 0)
        if scenario == 'resume':
            assert first and link.observe()
            assert link.port.exchange(link.beat(6)) is None
        elif scenario in ('new_zero', 'post_motion'):
            link.port.revoke(GOAL)
            assert link.c.recv(512) == b'revoke' and link.observe(goal=None)
            t = time.monotonic_ns()
            zero = t if scenario == 'new_zero' else first.zero_ack_ns
            x = 1 if scenario == 'post_motion' else 0
            link.c.send(f'pending 5 {zero} {t} {t} {t} {x} 0'.encode())
            assert link.port.stopped(link.binding, 6) is None
            assert link.c.recv(512) == b'stop 5' and not link.receive('stop', 5)
        else:
            assert first is None
    link.closed()

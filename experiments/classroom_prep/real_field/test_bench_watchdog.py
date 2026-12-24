"""MemoryWatchdog only. No ROS, web server or hardware."""
from contextlib import closing
import json
import os
import select
import time

import pytest

from .bench_watchdog import MemoryWatchdog, build
from .budget_bench import LegBudget, estimate
from .planned_driver import Binding, Heartbeat


LEG = LegBudget('a'*32, 'b'*32, 'test', 1.2, *estimate(1.2), 1.)
BOUND = Binding(LEG, b'n'*16)


@pytest.fixture(scope='module')
def binary(tmp_path_factory):
    return build(tmp_path_factory.mktemp('watchdog'))


@pytest.fixture
def driving(binary):
    with closing(MemoryWatchdog(binary, lambda: 1.)) as port:
        assert port.bind(BOUND)
        for seq in range(1, 9):
            beat = Heartbeat(BOUND, seq, 1., 1.2, (0. if seq < 8 else .03, 0.))
            assert port.exchange(beat).state == 'pending'
        assert port.last['linear_cm_s'] == 3
        yield port


def test_revoke_without_another_owner_tick(driving):
    driving.revoke('c'*32)
    assert not driving.revoked
    driving.revoke(LEG.goal_id)
    driving.revoke(LEG.goal_id)
    assert driving.revoked
    # No stopped() call. Inspect the child response independently.
    fd = driving._proc.stdout.fileno()
    assert select.select([fd], [], [], .5)[0]
    response = json.loads(os.read(fd, 2048))
    assert response['tick'] == 9 and response['zero_ack_at'] > 0
    assert response['linear_cm_s'] == response['angular_centirad_s'] == 0
    assert response['state'] == 'pending'
    assert not driving.release(BOUND)


def test_stop_receipt_consumed_once_then_four_fresh_wheel_reads(driving):
    driving.revoke(LEG.goal_id)
    assert not driving.exchange(Heartbeat(BOUND, 9, 1., 1.2, (.03, 0.)))
    for seq in range(9, 14):
        driving.revoke(LEG.goal_id)
        report = driving.stopped(BOUND, seq)
        assert report.seq == seq == driving.last['tick']
        assert report.state == ('confirmed' if seq == 13 else 'pending')
    assert driving.release(BOUND)


@pytest.mark.parametrize('reply', ['', '{"tick":'])
def test_host_deadline_even_when_fake_clock_frozen_or_partial_data(tmp_path, reply):
    child = tmp_path/'stall'
    child.write_text('#!/usr/bin/env python3\nimport sys, select\nsys.stdin.readline()\n'
                     f'print({reply!r}, end="", flush=True)\n'
                     'select.select([sys.stdin], [], [], 2.)\n')
    child.chmod(0o700)
    with closing(MemoryWatchdog(child, lambda: 1.)) as port:
        assert port.bind(BOUND)
        start = time.monotonic()
        port.revoke(LEG.goal_id)
        with pytest.raises(TimeoutError):
            port.stopped(BOUND, 1)
        assert time.monotonic() - start < 1.
        assert not port.stopped(BOUND, 1) and not port.release(BOUND)

"""#69 BENCH only. No real wheel or firmware evidence."""
from contextlib import contextmanager
import os
import signal
import socket
import subprocess
import time

import pytest

from experiments.classroom_prep.real_field.budget_bench import LegBudget, estimate
from experiments.classroom_prep.real_field.local_watchdog import LocalWatchdog
from experiments.classroom_prep.real_field.planned_driver import Binding, Heartbeat
from experiments.command_watchdog.continuous.test_leg_worker import missing_wheel_samples
from experiments.command_watchdog.opencr.stop_evidence.evidence import (
    Wire, evidence_dir, host_events, traced_worker,  # noqa: F401
)


@contextmanager
def bench(binary, board, trace):
    leg = LegBudget('01'+'00'*15, '02'+'00'*15, 'synthetic', 1.2,
                    *estimate(1.2), time.monotonic())
    binding = Binding(leg, b'n'*16)

    def tick(seq):
        if seq == 11:
            board.tick11_ns = time.monotonic_ns()
        return port.exchange(Heartbeat(binding, seq, time.monotonic(), 1.2, (0., 0.)))

    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, child, subprocess.Popen(
            [binary, 'link'], stdin=board._slave, stdout=child,
            env=dict(os.environ, C80_PRIVATE_TRACE=str(trace))) as proc:
        child.close()
        port = LocalWatchdog(host, mode='BENCH')
        try:
            assert port.bind(binding)
            yield proc, port, tick
        finally:
            port.close()
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=2)
            board.save(trace)


def drive(board, tick):
    for seq in range(1, 11):
        report = tick(seq)
        assert report and report.state == 'pending' and report.seq == seq
        # Approval is provided on tick 6. Every tick must match, not just the sum.
        assert len(board.heartbeats) == max(0, seq - 5)
        if seq < 6:
            assert not any(v or w for _, v, w in board.commands)
        time.sleep(.02)
    assert all(board._velocity)
    assert any(board.commands[-1][1:])
    assert missing_wheel_samples(board.commands, board.wheels) == 0


def check_first_read(row, packet):
    assert (row['op'], row['addr'], row['length']) == ('read', 10, 172)
    assert (packet['op'], packet['addr'], packet['length']) == ('read', 10, 172)
    assert row['start_ns'] <= packet['wire_ns']


def check_loss(board, path, cut_ns, loss):
    assert board.zero_seen.wait(timeout=.25)
    rows = board.save(path)
    calls = [e for e in rows if e['op'] in ('read', 'write', 'tx_only')
             and e['start_ns'] >= cut_ns]
    wire = [p for p in board.packets if p['wire_ns'] >= cut_ns]
    assert calls and wire, 'NO_POST_CUT_TRAFFIC'
    if calls[0]['op'] != 'read' or wire[0]['op'] != 'read':
        assert not any(e['op'] == 'read' for e in calls + wire)
        assert wire[0]['op'] == 'zero'
        assert calls[0]['start_ns'] < board.tick11_ns, 'OTHER_PRE_READ_FAILURE'
        pytest.fail('HOST_STOP_BEFORE_READ')
    check_first_read(calls[0], wire[0])
    assert calls[0]['rc'] == -3001 and calls[0]['command_hex'] == '-'  # COMM_RX_TIMEOUT
    assert len(wire) >= 2 and wire[0]['wire_ns'] < wire[1]['wire_ns']
    assert not any(p['reply_ns'] for p in wire)
    assert all(bool(p['board_rx_ns']) == (loss == 'return_cut') for p in wire)
    assert len(calls) >= 2 and calls[0]['end_ns'] <= calls[1]['start_ns']
    assert all((e['op'], e['addr'], e['length']) == ('tx_only', 150, 24)
               for e in calls[1:])
    assert all(p['op'] == 'zero' for p in wire[1:])
    assert len(calls) == len(wire) and all(c['rc'] == 0 for c in calls[1:])
    print('READ_REPLY_MISSING', loss, 'zero attempt, delivered=', loss == 'return_cut')


def check_reconnect(board, binary, path):
    expected = bytes(board._memory[150:174])
    assert any(expected)
    start = len(board.packets)
    board.mode = 'restore'
    with bench(binary, board, path) as (retry, _, tick):
        assert tick(1) is None
        assert retry.wait(timeout=2) == 3
    rows = host_events(path)
    wire = board.packets[start:]
    assert rows and wire
    check_first_read(rows[0], wire[0])
    assert not any(p['op'] in ('heartbeat', 'motion') for p in wire)
    assert not any(e['op'] in ('grant', 'accepted', 'write', 'tx_only') for e in rows)
    if rows[0]['rc'] == -3001 and not wire[0]['reply_ns']:
        assert rows[0]['command_hex'] == '-' and len(rows) == 1
        pytest.fail('RECONNECT_NO_RESPONSE')
    assert wire[0]['board_rx_ns'] and wire[0]['reply_ns']
    assert rows[0]['rc'] == rows[0]['error'] == 0
    assert rows[0]['command_hex'] == expected.hex()
    first = next(i for i, value in enumerate(expected, 150) if value)
    assert len(wire) == 1 and len(rows) == 2
    assert (rows[1]['op'], rows[1]['addr']) == ('residual', first)
    assert rows[0]['end_ns'] <= rows[1]['start_ns']
    print('RESIDUAL_REJECTED', 'read=10+172, matched=24, first=', first)


@pytest.mark.parametrize('loss', ['serial', 'kill', 'owner', 'silent', 'return_cut'])
@pytest.mark.parametrize('watchdog', [False, True], ids=['hold', 'heartbeat'])
def test_loss_after_motion(traced_worker, evidence_dir, loss, watchdog):
    trace = evidence_dir / 'initial.trace'
    with Wire(model_heartbeat=watchdog) as board:
        with bench(traced_worker, board, trace) as (proc, port, tick):
            drive(board, tick)
            count = len(board.commands)
            last = board.heartbeats[-1]
            if loss in ('serial', 'return_cut'):
                board.mark_cut('cut' if loss == 'serial' else 'no_reply')
                assert tick(11) is None
            elif loss == 'kill':
                proc.kill()
            elif loss == 'owner':
                port.close()
            # Silent keeps the socket open without another tick.
            assert proc.wait(timeout=2) == (-signal.SIGKILL if loss == 'kill' else 3)

        if loss in ('serial', 'return_cut'):
            check_loss(board, trace, board.cut_ns, loss)
        assert len(board.heartbeats) == 5
        if loss in ('owner', 'silent', 'return_cut'):
            zeros = board.commands[count:]
            assert zeros and all(v == w == 0 for _, v, w in zeros)
            assert zeros[0][0] - last < .5 and not board.firmware_stops
            assert board._velocity == (0, 0)
            return

        time.sleep(max(0., last + .7 - time.monotonic()))
        assert board._thread.is_alive() and len(board.commands) == count
        if watchdog:
            assert len(board.firmware_stops) == 1
            assert .5 <= board.firmware_stops[0] - last < .65
            assert board._velocity == (0, 0)
        else:
            assert not board.firmware_stops and all(board._velocity)
        board.save(trace)
        check_reconnect(board, traced_worker, evidence_dir / 'retry.trace')
        assert len(board.heartbeats) == 5
        assert not any(v or w for _, v, w in board.commands[count:])


@pytest.mark.parametrize('watchdog', [False, True], ids=['hold', 'heartbeat'])
def test_clean_new_approval(traced_worker, evidence_dir, watchdog):
    with Wire(model_heartbeat=watchdog) as board:
        # A bind by itself grants no motion. The second process has a new
        # synthetic reservation, startup zero ticks and #69 approval at seq 6.
        with bench(traced_worker, board, evidence_dir / 'bind.trace') as (proc, _, _tick):
            assert proc.wait(timeout=2) == 3
        assert not board.heartbeats and not board.commands and not board.packets
        trace = evidence_dir / 'approved.trace'
        with bench(traced_worker, board, trace) as (proc, port, tick):
            drive(board, tick)
            port.close()
            assert proc.wait(timeout=2) == 3
        rows = host_events(trace)
        check_first_read(rows[0], board.packets[0])
        assert rows[0]['command_hex'] == bytes(24).hex()
        assert rows[0]['rc'] == rows[0]['error'] == 0
        grant, = [e for e in rows if e['op'] == 'grant']
        pulses = [p for p in board.packets if p['op'] == 'heartbeat']
        assert len(pulses) == 5 and grant['end_ns'] <= pulses[0]['board_rx_ns']
        moving = [p for p in board.packets if p['op'] == 'motion']
        assert moving and grant['end_ns'] <= moving[0]['board_rx_ns']
        assert board._velocity == (0, 0)

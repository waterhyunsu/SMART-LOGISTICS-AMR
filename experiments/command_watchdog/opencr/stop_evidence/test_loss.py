"""#69 BENCH only. Contrast host stop, board-model stop, and no watchdog."""
from contextlib import contextmanager
import signal
import socket
import subprocess
import time
from threading import Event

import pytest

from experiments.classroom_prep.real_field.budget_bench import LegBudget, estimate
from experiments.classroom_prep.real_field.local_watchdog import LocalWatchdog
from experiments.classroom_prep.real_field.planned_driver import Binding, Heartbeat
from experiments.command_watchdog.continuous.test_leg_worker import (
    missing_wheel_samples, sdk_build, staged_worker,  # noqa: F401 (pytest fixtures)
)
from experiments.command_watchdog.mock_opencr import MockOpenCR


@contextmanager
def bench(binary, board, binding):
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, child, subprocess.Popen(
            [binary, 'link'], stdin=board._slave, stdout=child) as proc:
        child.close()
        port = LocalWatchdog(host, mode='BENCH')
        try:
            assert port.bind(binding)
            yield proc, port
        finally:
            port.close()
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=2)


@pytest.mark.parametrize('loss', ['serial', 'kill', 'owner', 'silent', 'return_cut'])
@pytest.mark.parametrize('watchdog', [False, True], ids=['hold', 'heartbeat'])
def test_loss_after_motion(staged_worker, loss, watchdog):
    leg = LegBudget('01'+'00'*15, '02'+'00'*15, 'synthetic', 1.2,
                    *estimate(1.2), time.monotonic())
    binding = Binding(leg, b'n'*16)

    def tick(seq):
        return Heartbeat(binding, seq, time.monotonic(), 1.2, (0., 0.))

    with MockOpenCR(model_heartbeat=watchdog) as board:
        handle = board._handle
        dropped = []
        received_zero = Event()
        lost_replies = []

        def cut(instruction, params):
            # No packets reach the board, including any attempted stop.
            if instruction == 3 and params[:2] == b'\x96\0':
                dropped.append(params[2:])
                if params[2:] == bytes(24):
                    received_zero.set()
            return None

        def no_reply(instruction, params):
            # Writes still arrive on a one-way failure. Their ACKs cannot.
            handle(instruction, params)
            lost_replies.append(instruction)
            if instruction == 3 and params == b"\x96\x00" + bytes(24):
                received_zero.set()
            return None

        with bench(staged_worker, board, binding) as (proc, port):
            for seq in range(1, 11):
                report = port.exchange(tick(seq))
                assert report and report.state == 'pending'
                time.sleep(.02)
            assert len(board.heartbeats) == 10 and all(board._velocity)
            assert any(board.commands[-1][1:])
            assert missing_wheel_samples(board.commands, board.wheels) == 0
            count = len(board.commands)
            last = board.heartbeats[-1]
            if loss in ('serial', 'return_cut'):
                board._handle = cut if loss == 'serial' else no_reply
                assert port.exchange(tick(11)) is None
            elif loss == 'kill':
                proc.kill()
            elif loss == 'owner':
                port.close()
            # For 'silent' the owner socket stays open but no tick arrives.
            assert proc.wait(timeout=2) == (-signal.SIGKILL if loss == 'kill' else 3)

        if loss in ('serial', 'return_cut'):
            # Allow the PTY reader to observe a final transmit-only packet.
            assert received_zero.wait(timeout=.25)
        assert len(board.heartbeats) == 10
        if loss in ('owner', 'silent', 'return_cut'):
            if loss == 'return_cut':
                assert lost_replies[0] == 2 and 3 in lost_replies
            # Writes still reach the board. Require delivered zero before board expiry.
            zeros = board.commands[count:]
            assert zeros and all(v == w == 0 for _, v, w in zeros)
            assert zeros[0][0] - last < .5 and not board.firmware_stops
            assert board._velocity == (0, 0)
            return

        if loss == 'serial':
            assert dropped and all(packet == bytes(24) for packet in dropped)
        time.sleep(max(0., last + .7 - time.monotonic()))
        assert board._thread.is_alive() and len(board.commands) == count
        assert any(board._memory[150:174])
        if watchdog:
            assert len(board.firmware_stops) == 1
            assert .5 <= board.firmware_stops[0] - last < .65
            assert board._velocity == (0, 0)
        else:
            assert not board.firmware_stops and all(board._velocity)

        # Same memory, no manual clearing and no new permission.
        board._handle = handle
        with bench(staged_worker, board, binding) as (retry, port):
            assert port.exchange(tick(1)) is None
            assert retry.wait(timeout=2) == 3
        assert len(board.heartbeats) == 10
        assert not any(v or w for _, v, w in board.commands[count:])

"""Run only the opt-in isolated ROS executable with a new virtual board."""
import os
import select
import socket
import subprocess
import time

import pytest

from experiments.command_watchdog.mock_opencr import MockOpenCR
from experiments.classroom_prep.real_field.budget_bench import LegBudget, estimate
from experiments.classroom_prep.real_field.planned_driver import Binding, Heartbeat
from experiments.classroom_prep.real_field.local_watchdog import LocalWatchdog


@pytest.mark.parametrize("case", [
    "normal", "delayed", "missing", "post", "blind", "missing-scan", "missing-twist",
])
def test_pump(case):
    complete = case in ("normal", "delayed")
    binary = os.getenv("MOVEIT_PUMP_TEST")
    if not binary:
        pytest.skip("requires isolated CMake bench_node")
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "OFF"
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with MockOpenCR() as board, host, child, subprocess.Popen(
            [binary, case], stdin=board._slave, stdout=child, stderr=subprocess.PIPE) as proc:
        child.close()
        port = LocalWatchdog(host, mode="BENCH")
        try:
            assert select.select([proc.stderr], [], [], 5)[0]
            line = proc.stderr.readline().strip()
            while line.startswith(b"[INFO]"):
                line = proc.stderr.readline().strip()
            assert len(line) in (32, 48), line
            leg = LegBudget('01'+'00'*15, '02'+'00'*15, 'synthetic',
                            1.2, *estimate(1.2), time.monotonic())
            binding = Binding(leg, bytes.fromhex(line.decode()))
            assert port.bind(binding)
            for seq in range(1, 11):
                report = port.exchange(Heartbeat(binding, seq, time.monotonic(), 1.2, (0., 0.)))
                assert report and report.seq == seq, (seq, board.commands)
                # bench_node grants at exchange 6. Count per exchange so a
                # premature refresh cannot hide behind a later missing one.
                assert len(board.heartbeats) == max(0, seq - 5)
                time.sleep(.025)
            if complete:
                port.revoke(leg.goal_id)
                for seq in range(11, 15):
                    time.sleep(.02)
                    report = port.stopped(binding, seq)
                    assert report and report.state == ("confirmed" if seq == 14 else "pending")
                assert port.release(binding)
            else:
                assert port.exchange(Heartbeat(binding, 11, time.monotonic(), 1.2, (0., 0.))) is None
            assert proc.wait(timeout=3) == (0 if complete else 3)
            # Neither a stop, release nor a rejected observation renews it.
            assert len(board.heartbeats) == 5
            assert [(v, w) for _, v, w in board.commands if v or w] == [(3, 0)]*3
            assert board.commands[-1][1:] == (0, 0)
        finally:
            port.close()

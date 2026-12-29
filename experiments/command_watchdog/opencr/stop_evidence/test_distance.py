"""Repeat the original #69 distance assertions with additional PTY/SDK timing."""
import os

import pytest

from experiments.command_watchdog import mock_opencr
from experiments.command_watchdog.continuous import test_leg_worker as original
from experiments.command_watchdog.opencr.stop_evidence.evidence import (
    Wire, evidence_dir, traced_worker,  # noqa: F401
)


@pytest.mark.skipif(os.getenv('MOVEIT_TEST_TWO_LEGS') != '1', reason='~110s PTY only')
def test_traced_round_trip(traced_worker, evidence_dir, monkeypatch):
    directions = iter(('out75', 'back75'))
    inspected = []

    class ObservedBoard(Wire):
        def __enter__(self):
            self.trace = evidence_dir / (next(directions) + '.trace')
            monkeypatch.setenv('C80_PRIVATE_TRACE', str(self.trace))
            return super().__enter__()

        def __exit__(self, *exc):
            super().__exit__(*exc)
            rows = self.save(self.trace)
            inspected.append((rows, self.packets))

    monkeypatch.setattr(mock_opencr, 'MockOpenCR', ObservedBoard)
    original.test_two_pty_legs(traced_worker)
    assert len(inspected) == 2
    for rows, packets in inspected:
        calls = [r for r in rows if r['op'] in ('read', 'write', 'tx_only')]
        assert calls and len(calls) == len(packets)
        assert any(r['op'] == 'accepted' for r in rows)
        for call, packet in zip(calls, packets):
            assert call['rc'] == call['error'] == 0
            assert packet['reply_ns'] and packet['board_rx_ns']
            assert call['start_ns'] <= packet['wire_ns'] <= call['end_ns']
            assert (call['addr'], call['length']) == (packet['addr'], packet['length'])

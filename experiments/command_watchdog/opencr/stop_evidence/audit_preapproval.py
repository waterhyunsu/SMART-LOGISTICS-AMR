"""Separate strict check for A. A clean zero tick is distinct from a bind alone."""
import pytest

from experiments.command_watchdog.opencr.stop_evidence.test_loss import (
    Wire, bench, evidence_dir, host_events, traced_worker,  # noqa: F401
)


def test_no_refresh_before_manual_approval(traced_worker, evidence_dir):
    path = evidence_dir / 'preapproval.trace'
    with Wire(model_heartbeat=True) as board:
        with bench(traced_worker, board, path) as (proc, port, tick):
            tick(1)  # #69 supplies manual approval only at seq 6.
            port.close()
            assert proc.wait(timeout=2) == 3
        rows = host_events(path)
        assert rows[0]['op'] == 'read' and rows[0]['command_hex'] == bytes(24).hex()
        assert rows[0]['rc'] == rows[0]['error'] == 0
        assert not any(r['op'] == 'grant' for r in rows)
        assert not any(r['rc'] or r['error'] for r in rows if r['op'] in ('read', 'write'))
        assert not any(v or w for _, v, w in board.commands)
        if board.heartbeats:
            pytest.fail('PRE_APPROVAL_HEARTBEAT')

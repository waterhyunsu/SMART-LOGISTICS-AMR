"""Report the manager's terminal planning result before the SIM observation window expires."""
from types import SimpleNamespace

import pytest

import verify_airport


@pytest.mark.parametrize("status", ["timeout", "failed", "rejected", "recovery_required"])
def test_plan_wait_reports_terminal_status_without_another_spin(monkeypatch, status):
    manager = SimpleNamespace(plan_status="pending")
    spins = []
    def complete(node, timeout_sec):
        assert not spins
        spins.append(node)
        node.plan_status = status

    monkeypatch.setattr(verify_airport.rclpy, "spin_once", complete)
    with pytest.raises(RuntimeError, match=f"initial plan: A reported {status}"):
        verify_airport.wait_plan(manager, lambda: False, "initial plan")
    assert spins == [manager]

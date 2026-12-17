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


def test_reply_after_deadline_cannot_complete_a_service_request(monkeypatch):
    clock = [0.]
    future = SimpleNamespace(done=lambda: clock[0] >= 0.11, result=lambda: "late")

    def delayed_reply(_node, timeout_sec):
        clock[0] += .11

    monkeypatch.setattr(verify_airport, "monotonic", lambda: clock[0])
    monkeypatch.setattr(verify_airport.rclpy, "spin_once", delayed_reply)
    with pytest.raises(TimeoutError, match="ROS request timed out"):
        verify_airport.result(None, future, timeout=.1)


@pytest.mark.parametrize("timeout", [float("nan"), float("inf"), -1., 0.])
def test_invalid_wait_budget_fails_before_polling(monkeypatch, timeout):
    monkeypatch.setattr(verify_airport.rclpy, "spin_once", lambda *a, **k: pytest.fail("unbounded poll"))
    with pytest.raises(ValueError):
        verify_airport.wait(None, lambda: False, timeout, "No response")


def test_unbounded_goal_timeout_rejected_before_starting_ros(monkeypatch):
    import sys

    monkeypatch.setattr(sys, "argv", [
        "verify_airport.py", "mission", "one-bag", "costs.json", "result.json", "--goal-timeout", "nan",
    ])
    monkeypatch.setattr(verify_airport, "require_airport_sim", lambda: None)
    monkeypatch.setattr(verify_airport.rclpy, "init", lambda **k: pytest.fail("started ROS"))
    with pytest.raises(SystemExit) as stop:
        verify_airport.main()
    assert stop.value.code == 2

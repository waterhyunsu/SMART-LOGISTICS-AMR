"""Exercise the airport tools before they can start ROS or a simulator."""
from pathlib import Path
import runpy
import sys
from unittest.mock import Mock

import pytest

import run_case

HERE = Path(__file__).resolve().parent


@pytest.mark.parametrize("policy", ["fifo", "optimized", "one-bag", "two-slots", "slot-stop"])
@pytest.mark.parametrize("domain", ["0", "3", "003"])
def test_trial_rejects_reserved_domain_before_creating_results(tmp_path, monkeypatch, policy, domain):
    monkeypatch.setenv("ROS_DOMAIN_ID", domain)
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "test_airport")
    results = tmp_path / "results"
    monkeypatch.setattr(sys, "argv", ["run_case.py", policy, str(results)])
    monkeypatch.setattr(run_case.subprocess, "Popen", Mock(side_effect=AssertionError("started a process")))
    with pytest.raises(SystemExit) as stop:
        run_case.main()
    assert stop.value.code == 2
    assert not results.exists()


@pytest.mark.parametrize("domain", ["0", "3", "003"])
def test_direct_entry_points_reject_reserved_domain_before_initialization(monkeypatch, domain):
    import rclpy
    import verify_airport

    monkeypatch.setenv("ROS_DOMAIN_ID", domain)
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "test_airport")
    monkeypatch.setattr(rclpy, "init", Mock(side_effect=AssertionError("started ROS")))
    monkeypatch.setattr(sys, "argv", ["verify_airport.py", "init"])
    with pytest.raises(SystemExit) as stop:
        verify_airport.main()
    assert stop.value.code == 2
    monkeypatch.setattr(sys, "argv", ["verify_slot_stop.py", "d"])
    with pytest.raises((ValueError, RuntimeError), match="domain"):
        runpy.run_path(str(HERE / "verify_slot_stop.py"), run_name="__main__")
    setup = runpy.run_path(str(HERE / "airport.launch.py"))["setup"]
    with pytest.raises((ValueError, RuntimeError), match="domain"):
        setup(None)


def test_common_environment_requires_local_discovery_and_a_partition(monkeypatch):
    from sim_environment import require_airport_sim

    monkeypatch.setenv("ROS_DOMAIN_ID", "113")
    monkeypatch.setenv("GZ_PARTITION", "test_airport")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    with pytest.raises(ValueError, match="LOCALHOST"):
        require_airport_sim()
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.delenv("GZ_PARTITION")
    with pytest.raises(ValueError, match="GZ_PARTITION"):
        require_airport_sim()
    monkeypatch.setenv("GZ_PARTITION", "test_airport")
    require_airport_sim()


@pytest.mark.parametrize("peers", ["192.0.2.10", "localhost;other-host", "127.0.0.1;2001:db8::1"])
def test_explicit_remote_peers_stop_the_trial_before_launch(tmp_path, monkeypatch, peers):
    monkeypatch.setenv("ROS_DOMAIN_ID", "106")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "test_local_peers")
    monkeypatch.setenv("ROS_STATIC_PEERS", peers)
    root = tmp_path / "evidence"
    monkeypatch.setattr(sys, "argv", ["run_case.py", "one-bag", str(root)])
    monkeypatch.setattr(run_case.subprocess, "Popen", Mock(side_effect=AssertionError("started a process")))
    with pytest.raises(SystemExit) as stop:
        run_case.main()
    assert stop.value.code == 2 and not root.exists()


@pytest.mark.parametrize("peers", ["", "localhost", "127.0.0.2;::1"])
def test_loopback_peers_are_allowed(monkeypatch, peers):
    from sim_environment import require_airport_sim

    monkeypatch.setenv("ROS_DOMAIN_ID", "106")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "test_local_peers")
    monkeypatch.setenv("ROS_STATIC_PEERS", peers)
    require_airport_sim()

"""Exercise runner shutdown with inert child processes, without any ROS graph."""
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import pytest

import run_case


def test_terminating_runner_reaps_owned_launch_and_verifier(tmp_path):
    for name in ("run_case.py", "sim_environment.py"):
        shutil.copy(run_case.HERE / name, tmp_path)
    # Each stand-in records its PID after installing its signal handlers.
    scripts = {
        "simulator": (
            "signal.signal(signal.SIGINT, signal.SIG_IGN)\n"
            "signal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
        ),
        "ros2": "subprocess.Popen([sys.executable, str(Path(__file__).with_name('simulator'))])\n",
        "verify_airport.py": "",
    }
    for name, setup in scripts.items():
        script = tmp_path / name
        script.write_text(
            f"#!{sys.executable}\nimport os, signal, subprocess, sys\nfrom pathlib import Path\n"
            + setup
            + "Path(__file__).with_suffix('.pid').write_text(str(os.getpid()))\nsignal.pause()\n"
        )
        script.chmod(0o755)
    markers = [tmp_path / "ros2.pid", tmp_path / "verify_airport.pid"]
    orphan = tmp_path / "simulator.pid"
    env = dict(os.environ, PATH=f"{tmp_path}:{os.environ['PATH']}", ROS_DOMAIN_ID="113",
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", GZ_PARTITION="test_shutdown")
    runner = subprocess.Popen([sys.executable, str(tmp_path / "run_case.py"), "fifo", str(tmp_path / "logs")],
                              env=env, start_new_session=True)
    try:
        deadline = time.monotonic() + 5
        while not all(m.exists() and m.stat().st_size for m in (*markers, orphan)):
            assert runner.poll() is None and time.monotonic() < deadline
            time.sleep(0.02)
        runner.terminate()
        assert runner.wait(timeout=6) == 128 + signal.SIGTERM
        for marker in markers:
            assert not Path("/proc", marker.read_text()).exists(), f"{marker.name} survived the runner"
        deadline = time.monotonic() + 2
        child_stat = Path("/proc", orphan.read_text(), "stat")
        while child_stat.exists():
            try:
                if child_stat.read_text().split()[2] == "Z":
                    break
            except FileNotFoundError:
                break
            assert time.monotonic() < deadline, "simulator survived its launcher"
            time.sleep(0.02)
    finally:
        if runner.poll() is None:
            runner.kill()
            runner.wait()
        for marker in (*markers, orphan):
            if marker.exists() and marker.read_text():
                try:
                    pid = int(marker.read_text())
                    if os.fsencode(tmp_path) in Path(f"/proc/{pid}/cmdline").read_bytes():
                        os.kill(pid, signal.SIGKILL)
                except (FileNotFoundError, ProcessLookupError):
                    pass


def test_fifo_fails_if_nav2_dies_after_the_mission(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "113")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "test_launch_failure")
    monkeypatch.setattr(sys, "argv", ["run_case.py", "fifo", str(tmp_path)])

    def start(cmd, *, stdout, **kwargs):
        if cmd[:2] == ["ros2", "launch"]:
            stdout.write("[ERROR] [collision_monitor]: process has died [exit code -11]\n")

    monkeypatch.setattr(run_case.subprocess, "Popen", start)
    monkeypatch.setattr(run_case.subprocess, "run", lambda *args, **kwargs: None)
    monkeypatch.setattr(run_case, "stop", lambda process: None)
    with pytest.raises(RuntimeError, match="fifo.launch.log"):
        run_case.main()


@pytest.mark.parametrize("policy", ["fifo", "slot-stop"])
@pytest.mark.parametrize("mission_fails, shutdown_fails", [(False, False), (False, True), (True, True)])
def test_ready_trial_stops_its_own_nav2_before_signaling_launch(
        tmp_path, monkeypatch, policy, mission_fails, shutdown_fails):
    from uuid import UUID

    monkeypatch.setenv("ROS_DOMAIN_ID", "113")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "test_lifecycle_stop")
    monkeypatch.setattr(sys, "argv", ["run_case.py", policy, str(tmp_path)])
    events = []
    audited = []
    monkeypatch.setattr(run_case, "save_trip_audit", lambda root, policy: audited.append((root, policy)))

    def start(cmd, **kwargs):
        events.append(("start", cmd))
        return cmd

    def run(cmd, **kwargs):
        mode = cmd[3]
        events.append((mode, cmd))
        if (mode == "mission" and mission_fails) or (mode == "shutdown" and shutdown_fails):
            raise subprocess.CalledProcessError(1, cmd)

    monkeypatch.setattr(run_case.subprocess, "Popen", start)
    monkeypatch.setattr(run_case.subprocess, "run", run)
    monkeypatch.setattr(run_case, "stop", lambda cmd: events.append(("signal", cmd)))
    if mission_fails or shutdown_fails:
        with pytest.raises(subprocess.CalledProcessError) as error:
            run_case.main()
        assert error.value.cmd[3] == ("mission" if mission_fails else "shutdown")
    else:
        run_case.main()
    assert audited == ([] if mission_fails or shutdown_fails else [(tmp_path, policy)])
    launch = events[0][1]
    token = next(arg.split(":=", 1)[1] for arg in launch if arg.startswith("trial_id:="))
    assert UUID(token).hex == token
    shutdown_cmd, = [cmd for event, cmd in events if event == "shutdown"]
    assert shutdown_cmd[-1] == token
    signals = [cmd for event, cmd in events if event == "signal"]
    assert len(signals) == 3 and signals[-1] == launch
    assert events.index(("shutdown", shutdown_cmd)) < events.index(("signal", signals[0]))


@pytest.mark.parametrize(("option", "server", "action", "message"), [
    ("--trace-planner-acks", "planner_server", "compute_path_to_pose", "planner handshake"),
    ("--trace-follow-acks", "controller_server", "follow_path", "FollowPath handshake"),
])
def test_requested_probe_is_scoped_to_nav2_and_must_record_a_handshake(
        tmp_path, monkeypatch, option, server, action, message):
    monkeypatch.setenv("ROS_DOMAIN_ID", "113")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "test_missing_probe")
    probe = tmp_path / "probe.so"
    probe.touch()
    monkeypatch.setattr(sys, "argv", ["run_case.py", "one-bag", str(tmp_path),
                                     option, str(probe)])
    starts = []
    monkeypatch.setattr(run_case.subprocess, "Popen", lambda cmd, **kw: starts.append(cmd))
    monkeypatch.setattr(run_case.subprocess, "run", lambda *args, **kwargs: None)
    monkeypatch.setattr(run_case, "stop", lambda proc: None)
    monkeypatch.setattr(run_case, "save_trip_audit", lambda *args: pytest.fail("missing capture"))
    with pytest.raises(RuntimeError, match=message):
        run_case.main()
    assert starts[0][starts[0].index("--launch-prefix-filter") + 1] == f"^(bt_navigator|{server})$"
    assert f"MOVEIT_SIM_ACK_ACTION={action} " in starts[0][starts[0].index("--launch-prefix") + 1]
    assert all("--launch-prefix" not in cmd for cmd in starts[1:])


@pytest.mark.parametrize("filename", ["opt.shutdown.log", "optimized.json", "optimized.trajectory.csv",
                                      "optimized.audit.json"])
def test_existing_evidence_blocks_start_before_cleanup_or_results_can_be_lost(
        tmp_path, monkeypatch, filename):
    from contextlib import nullcontext

    existing = tmp_path / filename
    existing.write_text("previous run")
    monkeypatch.setenv("ROS_DOMAIN_ID", "92")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "test_existing_trial")
    monkeypatch.setattr(run_case, "reserve_trial", nullcontext)
    monkeypatch.setattr(sys, "argv", ["run_case.py", "optimized", str(tmp_path)])
    launched = []
    monkeypatch.setattr(run_case.subprocess, "Popen", lambda cmd, **kw: launched.append(cmd))
    monkeypatch.setattr(run_case.subprocess, "run", lambda *a, **k: None)
    monkeypatch.setattr(run_case, "stop", lambda _: None)
    monkeypatch.setattr(run_case, "save_trip_audit", lambda *args: None)
    with pytest.raises(FileExistsError):
        run_case.main()
    assert launched == [] and existing.read_text() == "previous run"

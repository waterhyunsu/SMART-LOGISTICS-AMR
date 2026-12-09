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

"""Check venv selection without starting ROS or opening a port."""
from pathlib import Path
import subprocess

import pytest


LAUNCH = Path(__file__).with_name("run_unified_mock.sh")


@pytest.mark.parametrize("name", ["relative", "/missing-mock-venv"])
def test_unusable_environment_cannot_fall_back_to_system_python(tmp_path, name):
    proc = subprocess.run(
        ["bash", LAUNCH, tmp_path / "empty.sqlite", "arrive"],
        env={"PATH": "/usr/bin:/bin", "VIRTUAL_ENV": name},
        capture_output=True, text=True, timeout=5)
    assert proc.returncode == 2 and "test venv" in proc.stderr
    assert not list(tmp_path.iterdir())


def test_only_interpreter_crosses_isolation_boundary(tmp_path):
    # Use a stand-in for the two local setup files and interpreter.
    root = tmp_path / "repo"
    launcher = root / "experiments/classroom_prep/dispatch/run_unified_mock.sh"
    launcher.parent.mkdir(parents=True)
    (root / "ros2_ws/install").mkdir(parents=True)
    (root / "ros2_ws/install/local_setup.bash").touch()
    launcher.write_text(LAUNCH.read_text().replace("source /opt/ros/jazzy/setup.bash", ":"))
    venv = tmp_path / "test env"
    (venv / "bin").mkdir(parents=True)
    (venv / "pyvenv.cfg").touch()
    interpreter = venv / "bin/python"
    interpreter.write_text("""#!/bin/bash
set -e
[[ $ROS_DOMAIN_ID == 96 && $ROS_AUTOMATIC_DISCOVERY_RANGE == OFF ]]
[[ ! -v ROS_STATIC_PEERS && ! -v VIRTUAL_ENV && ! -v NAV_A_URL ]]
[[ $PYTHONPATH != *unsafe* && "$1" == -B && "$2" == -m ]]
[[ "$3" == experiments.classroom_prep.dispatch.unified_mock && "$6" == --scenario ]]
echo mock-only
""")
    interpreter.chmod(0o700)
    result = subprocess.run(
        ["bash", launcher, tmp_path / "empty.sqlite", "arrive"],
        env={"VIRTUAL_ENV": str(venv), "PATH": "/usr/bin:/bin",
             "ROS_STATIC_PEERS": "unsafe", "ROS_DOMAIN_ID": "20",
             "PYTHONPATH": "unsafe", "NAV_A_URL": "unsafe", "TMPDIR": str(tmp_path)},
        check=True, timeout=5, capture_output=True, text=True)
    assert result.stdout.splitlines()[-1] == "mock-only"

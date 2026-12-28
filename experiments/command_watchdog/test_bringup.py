"""Build the launch actions without starting any driver or opening a port."""
import hashlib
import json
from pathlib import Path
from runpy import run_path
from unittest.mock import patch

import pytest


@pytest.fixture
def bundle(tmp_path, monkeypatch):
    pytest.importorskip("launch_ros")
    monkeypatch.setenv("TURTLEBOT3_MODEL", "waffle_pi")
    monkeypatch.setenv("LDS_MODEL", "LDS-02")
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    module = run_path(str(Path(__file__).with_name("guarded.launch.py")))
    hashes = {}
    for name in module["REQUIRED"]:
        f = tmp_path / name
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_bytes(b"test fixture")
        hashes[name] = hashlib.sha256(f.read_bytes()).hexdigest()
    (tmp_path / "sha256.json").write_text(json.dumps(hashes))
    return module, tmp_path


def test_launch_uses_only_guarded_driver_and_one_corrector(bundle):
    from launch.actions import ExecuteProcess
    from launch_ros.actions import Node
    module, root = bundle
    from types import SimpleNamespace
    with patch("ament_index_python.packages.get_package_share_directory", return_value=str(root)), \
            patch("launch.event_handlers.OnProcessIO", wraps=module["OnProcessIO"]) as handler, \
            patch.dict(module["build"].__globals__, OnProcessIO=handler):
        actions = module["build"](root, "", "false", "/dev/ttyACM0", str(root / "waffle_pi.yaml"))
    processes = [a for a in actions if isinstance(a, ExecuteProcess)]
    assert len(processes) == 1 and not isinstance(processes[0], Node)
    assert handler.call_args.kwargs["target_action"] is actions[-1]
    receive = handler.call_args.kwargs["on_stdout"]
    assert receive(SimpleNamespace(text=b"other\nMOVEIT_IMU_")) is None
    driver, = receive(SimpleNamespace(text=b"READY\n"))
    assert isinstance(driver, Node)
    assert receive(SimpleNamespace(text=b"MOVEIT_IMU_READY\n")) is None
    from launch import LaunchContext
    context = LaunchContext()
    args = [context.perform_substitution(s) for part in driver.cmd for s in part]
    assert str(root / "turtlebot3_ros") in args
    assert "diff_drive_controller:imu:=/moveit/imu_corrected" in args
    assert not any("cmd_vel:=" in arg for arg in args)


@pytest.mark.parametrize("change", ["time", "namespace", "port", "yaml", "hash", "manifest", "model", "nested"])
def test_rejects_incompatible_settings_before_start(bundle, monkeypatch, change):
    module, root = bundle
    if change == "model":
        monkeypatch.setenv("TURTLEBOT3_MODEL", "burger")
    if change == "nested":
        monkeypatch.setenv("MOVEIT_IMU_TRIAL", "1")
    if change == "hash":
        (root / "turtlebot3_ros").write_bytes(b"other driver")
    if change == "manifest":
        (root / "sha256.json").write_text("{}")
    with pytest.raises(RuntimeError):
        module["build"](root, "other" if change == "namespace" else "",
                        "true" if change == "time" else "false",
                        "/dev/ttyACM1" if change == "port" else "/dev/ttyACM0",
                        str(root / ("other.yaml" if change == "yaml" else "waffle_pi.yaml")))

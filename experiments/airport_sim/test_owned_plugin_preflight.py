"""An incompatible slot-stop plugin must fail before spawning any SIM process."""
import sys

import pytest

import run_case


@pytest.mark.parametrize("policy", ["slot-stop", "one-bag-stop"])
def test_unloadable_motion_plugin_rejected_before_gazebo(tmp_path, monkeypatch, capsys, policy):
    plugin = tmp_path / "libmoveit_sim_identity.so"
    plugin.write_bytes(b"unusable build")
    result = tmp_path / "results"
    monkeypatch.setenv("ROS_DOMAIN_ID", "82")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.delenv("ROS_STATIC_PEERS", raising=False)
    monkeypatch.setenv("GZ_PARTITION", "moveit_invalid_plugin")
    monkeypatch.setattr(sys, "argv", ["run_case.py", policy, str(result),
                                     "--owned-follow-plugin", str(plugin)])
    monkeypatch.setattr(run_case.subprocess, "Popen", lambda *a, **kw: pytest.fail("started Gazebo"))
    with pytest.raises(SystemExit) as err:
        run_case.main()
    assert err.value.code == 2 and "rebuild" in capsys.readouterr().err
    assert not result.exists()


def test_build_tree_without_guarded_behavior_install_is_rejected(tmp_path, monkeypatch, capsys):
    bt = tmp_path / "lib" / "libmoveit_airport_obstacle.so"
    bt.parent.mkdir()
    bt.touch()
    monkeypatch.setattr(sys, "argv", ["run_case.py", "one-bag", str(tmp_path / "out"),
                                     "--obstacle-wait-plugin", str(bt)])
    with pytest.raises(SystemExit) as err:
        run_case.main()
    assert err.value.code == 2 and "cmake --install" in capsys.readouterr().err
    assert not (tmp_path / "out").exists()


def test_combined_profile_rejects_old_owned_backup(tmp_path, monkeypatch, capsys):
    for name in ("lib/libmoveit_airport_obstacle.so", "lib/libmoveit_airport_guarded_backup.so",
                 "lib/libmoveit_sim_identity.so", "share/moveit_airport_obstacle/behavior_plugin.xml",
                 "share/ament_index/resource_index/nav2_core__pluginlib__plugin/moveit_airport_obstacle"):
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()
    from types import SimpleNamespace
    monkeypatch.setattr(run_case.ctypes, "CDLL", lambda path: SimpleNamespace(moveit_airport_motion_abi=lambda: 1))
    monkeypatch.setattr(sys, "argv", ["run_case.py", "slot-stop", str(tmp_path / "out"),
                                     "--owned-follow-plugin", str(tmp_path / "lib/libmoveit_sim_identity.so"),
                                     "--obstacle-wait-plugin", str(tmp_path / "lib/libmoveit_airport_obstacle.so")])
    with pytest.raises(SystemExit) as err:
        run_case.main()
    assert err.value.code == 2 and "rebuild" in capsys.readouterr().err
    assert not (tmp_path / "out").exists()

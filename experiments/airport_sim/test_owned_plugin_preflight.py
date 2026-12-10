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

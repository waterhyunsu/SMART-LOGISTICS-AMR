"""Check process scoping using launch actions only. No node is started."""
from pathlib import Path
from runpy import run_path

import pytest


def test_async_mode_scoped_to_imu_trial(monkeypatch):
    pytest.importorskip("launch_ros")
    from launch import LaunchContext
    from launch.actions import ExecuteProcess, GroupAction, LogInfo

    mode = "RMW_FASTRTPS_PUBLICATION_MODE"
    monkeypatch.setenv(mode, "SYNCHRONOUS")
    launch = run_path(str(Path(__file__).with_name("waffle_imu.launch.py")))
    driver = LogInfo(msg="stand-in")
    context = LaunchContext()
    observed = []

    def inspect_actions(actions):
        for action in actions:
            if action is driver or isinstance(action, ExecuteProcess):
                role = "driver" if action is driver else "corrector"
                observed.append((role, context.environment.get(mode)))
            elif isinstance(action, GroupAction):
                inspect_actions(action.get_sub_entities())
            else:
                action.execute(context)

    inspect_actions(launch["with_yaw_correction"](driver).entities)
    assert context.environment[mode] == "SYNCHRONOUS"
    assert observed == [("corrector", "ASYNCHRONOUS"), ("driver", "ASYNCHRONOUS")]

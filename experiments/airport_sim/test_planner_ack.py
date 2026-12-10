"""Only the airport SIM planner and controller get a larger action acknowledgement window."""
from pathlib import Path
from runpy import run_path
from unittest.mock import Mock
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import pytest
import yaml


@pytest.fixture
def launch_profile(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "83")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "airport_ack_profile_test")
    monkeypatch.delenv("ROS_STATIC_PEERS", raising=False)
    setup = run_path(str(Path(__file__).with_name("airport.launch.py")))["setup"]
    # Keep the generated launch inputs available for inspection without starting Gazebo.
    scratch = Mock()
    scratch.name = str(tmp_path)
    monkeypatch.setitem(setup.__globals__, "TemporaryDirectory", lambda **_: scratch)

    def generate(stock_settings):
        params = tmp_path / "params" / "nav2_params.yaml"
        params.parent.mkdir()
        params.write_text(yaml.safe_dump(stock_settings))
        monkeypatch.setitem(setup.__globals__, "get_package_share_directory",
                            lambda name: str(tmp_path) if name == "nav2_bringup" else get_package_share_directory(name))
        context = LaunchContext()
        context.launch_configurations.update(trial_id="", headless="True", use_rviz="False")
        setup(context)
        return yaml.safe_load((tmp_path / "nav2_params.yaml").read_text())["bt_navigator"]["ros__parameters"]

    return generate


@pytest.fixture
def stock_profile():
    params = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
    return yaml.safe_load(params.read_text())


def test_airport_launch_changes_only_the_two_path_action_timeouts(launch_profile, stock_profile):
    stock_settings = stock_profile["bt_navigator"]["ros__parameters"]
    stock_settings.pop("default_nav_to_pose_bt_xml", None)
    settings = launch_profile(stock_profile)
    tree = ET.parse(settings.pop("default_nav_to_pose_bt_xml"))
    assert settings == stock_settings
    stock_bt = Path(get_package_share_directory("nav2_bt_navigator")) / "behavior_trees"
    original = ET.parse(stock_bt / "navigate_to_pose_w_replanning_and_recovery.xml")
    for action in ("ComputePathToPose", "FollowPath"):
        nodes = list(tree.iter(action))
        assert len(nodes) == 1
        assert nodes[0].attrib.pop("server_timeout", None) == "100"
    assert ET.tostring(tree.getroot()) == ET.tostring(original.getroot())


def test_explicit_navigation_tree_is_preserved(launch_profile, stock_profile):
    settings = stock_profile["bt_navigator"]["ros__parameters"]
    settings["default_nav_to_pose_bt_xml"] = "/custom/navigation/tree.xml"
    assert launch_profile(stock_profile) == settings

"""Only airport SIM path planning gets a larger action acknowledgement window."""
from pathlib import Path
from runpy import run_path
from unittest.mock import Mock
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import yaml


def test_airport_launch_changes_only_the_planner_action_timeout(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "83")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GZ_PARTITION", "airport_ack_profile_test")
    monkeypatch.delenv("ROS_STATIC_PEERS", raising=False)
    setup = run_path(str(Path(__file__).with_name("airport.launch.py")))["setup"]
    # Keep the generated launch inputs available for inspection without starting Gazebo.
    scratch = Mock()
    scratch.name = str(tmp_path)
    monkeypatch.setitem(setup.__globals__, "TemporaryDirectory", lambda **_: scratch)
    context = LaunchContext()
    context.launch_configurations.update(trial_id="", headless="True", use_rviz="False")
    setup(context)
    settings = yaml.safe_load((tmp_path / "nav2_params.yaml").read_text())["bt_navigator"]["ros__parameters"]
    stock = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
    stock_settings = yaml.safe_load(stock.read_text())["bt_navigator"]["ros__parameters"]
    tree = ET.parse(settings.pop("default_nav_to_pose_bt_xml"))
    stock_tree = stock_settings.pop("default_nav_to_pose_bt_xml", None)
    assert settings == stock_settings
    stock_bt = Path(get_package_share_directory("nav2_bt_navigator")) / "behavior_trees"
    original = ET.parse(stock_tree or stock_bt / "navigate_to_pose_w_replanning_and_recovery.xml")
    actions = list(tree.iter("ComputePathToPose"))
    assert len(actions) == 1
    assert actions[0].attrib.pop("server_timeout") == "100"
    assert ET.tostring(tree.getroot()) == ET.tostring(original.getroot())

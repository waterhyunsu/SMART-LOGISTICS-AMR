from pathlib import Path
from runpy import run_path
from xml.etree import ElementTree as ET

import pytest


@pytest.fixture
def select_profile(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    return run_path(str(Path(__file__).with_name("airport.launch.py")))["lifecycle_reply_profile"]


def test_only_observed_lifecycle_writers_get_a_longer_match_window(select_profile):
    root = ET.parse(select_profile({"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"})).getroot()
    nodes = ("map_server", "controller_server", "smoother_server", "waypoint_follower",
             "velocity_smoother", "collision_monitor")
    assert sorted(profile.get("profile_name") for profile in root) == sorted(
        f"rr/{node}/change_stateReply" for node in nodes)
    for profile in root:
        assert profile.tag.endswith("}publisher")
        assert profile.findtext(".//{*}kind") == "RELIABLE"
        assert profile.findtext(".//{*}max_blocking_time/{*}sec") == "0"
        assert profile.findtext(".//{*}max_blocking_time/{*}nanosec") == "500000000"


@pytest.mark.parametrize("settings", [
    {"RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp"},
    {"FASTRTPS_DEFAULT_PROFILES_FILE": "site.xml"},
    {"FASTDDS_DEFAULT_PROFILES_FILE": "site.xml"},
    {"SKIP_DEFAULT_XML": "1"},
])
def test_explicit_middleware_settings_take_precedence(select_profile, settings):
    assert select_profile({"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", **settings}) is None


def test_implicit_working_directory_profile_takes_precedence(select_profile):
    Path("DEFAULT_FASTRTPS_PROFILES.xml").touch()
    assert select_profile({"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}) is None


def test_zero_skip_flag_allows_a_profile(select_profile):
    assert select_profile({"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", "SKIP_DEFAULT_XML": "0"})

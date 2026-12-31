"""기체용 실행 구성을 펼쳐 확인한다. 노드와 장치를 시작하지 않는다."""
from pathlib import Path
import tempfile

import pytest
import yaml

from . import onboard_nav


def local_env():
    return dict(ROS_DOMAIN_ID='150', ROS_DISTRO='jazzy', SKIP_DEFAULT_XML='1',
                RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                TURTLEBOT3_MODEL='waffle_pi', LDS_MODEL='LDS-02')


@pytest.mark.parametrize('change', [
    {'ROS_STATIC_PEERS': '10.1.1.1'}, {'ROS_STATIC_PEERS': ''}, {'ROS_DOMAIN_ID': '0'},
    {'ROS_DOMAIN_ID': '233'}, {'ROS_DOMAIN_ID': '010'}, {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'},
    {'ROS_NAMESPACE': 'sim'}, {'ROS_DISCOVERY_SERVER': 'other'}, {'SKIP_DEFAULT_XML': '0'},
    {'FASTDDS_ENVIRONMENT_FILE': 'profile'}, {'ROS_REMAP_ARGS': '/cmd_vel:=/other'},
    {'MOVEIT_FIELD_PTY': '1'}, {'MOVEIT_OFFLINE_REPLAY': '1'}, {'ROS_DISTRO': 'humble'},
])
def test_rejects_nonlocal_or_ambiguous_environment(change):
    onboard_nav.check_env(local_env())
    with pytest.raises(ValueError):
        onboard_nav.check_env(local_env() | change)


@pytest.fixture
def files(tmp_path, monkeypatch):
    pytest.importorskip('launch_ros')
    from ament_index_python.packages import get_package_share_directory
    root = Path(__file__).resolve().parents[3]
    monkeypatch.syspath_prepend(str(root / 'ros2_ws/src/amr_navigation'))
    from amr_navigation.real_params import OVERRIDES, build
    base = Path(get_package_share_directory('nav2_bringup')) / 'params/nav2_params.yaml'
    params = build(yaml.safe_load(base.read_text()), yaml.safe_load(OVERRIDES.read_text()))
    config = tmp_path / 'params.yaml'
    config.write_text(yaml.safe_dump(params))
    floor = tmp_path / 'map.yaml'
    floor.write_text('image: synthetic.pgm\n')
    return config, floor


@pytest.mark.parametrize('node,key,value', [
    ('amcl', 'set_initial_pose', True),
    ('amcl', 'use_sim_time', True),
    ('controller_server', 'enable_stamped_cmd_vel', False),
    ('collision_monitor', 'enabled', False),
    ('collision_monitor', 'cmd_vel_out_topic', '/drynav/out'),
])
def test_refuses_unsafe_parameters_before_launch(files, node, key, value):
    config, floor = files
    params = yaml.safe_load(config.read_text())
    params[node]['ros__parameters'][key] = value
    config.write_text(yaml.safe_dump(params))
    with pytest.raises(ValueError), onboard_nav.launch_description(config, floor, local_env()):
        pass


def test_no_implicit_map_or_remote_domain(files):
    config, _ = files
    relative = Path('map.yaml')
    remote = local_env() | {'ROS_STATIC_PEERS': '10.1.1.1'}
    with pytest.raises(ValueError), onboard_nav.launch_description(config, relative, local_env()):
        pass
    with pytest.raises(ValueError), onboard_nav.launch_description(*files, remote):
        pass


def test_jazzy_launch_includes_only_localization_and_navigation(files, monkeypatch, tmp_path):
    from launch import LaunchContext, LaunchDescription
    from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                                OpaqueFunction, SetLaunchConfiguration)
    from launch_ros.actions import Node

    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path))
    context = LaunchContext()
    packages = []

    def inspect(action):
        if isinstance(action, Node):
            packages.append(action.node_package)
        elif isinstance(action, (DeclareLaunchArgument, SetLaunchConfiguration, OpaqueFunction)):
            for child in action.execute(context) or ():
                inspect(child)
        elif isinstance(action, IncludeLaunchDescription):
            inspect(action.launch_description_source.get_launch_description(context))
        elif isinstance(action, (LaunchDescription, GroupAction)):
            children = (action.entities if isinstance(action, LaunchDescription)
                        else action.get_sub_entities())
            for child in children:
                inspect(child)

    original = files[0].read_bytes()
    with onboard_nav.launch_description(*files, local_env()) as description:
        inspect(description)
        options = context.launch_configurations
        generated = Path(options['params_file'])
        config = yaml.safe_load(generated.read_text())
        assert config['controller_server']['ros__parameters']['FollowPath']['plugin'] == (
            'moveit_field::LockedRPP')
        grid = config['global_costmap']['global_costmap']['ros__parameters']
        assert grid['obstacle_layer']['plugin'] == 'moveit_field::ObservedObstacles'
        assert grid['update_frequency'] == grid['publish_frequency'] == 1.0
    assert not generated.exists()
    assert files[0].read_bytes() == original
    assert options['map'] == str(files[1])
    for name in ('autostart', 'use_sim_time', 'use_composition', 'use_respawn'):
        assert options[name].lower() == 'false'
    assert {'nav2_map_server', 'nav2_amcl', 'nav2_controller', 'nav2_planner',
            'nav2_collision_monitor', 'nav2_bt_navigator'} <= set(packages)
    assert all(name.startswith('nav2_') for name in packages)
    assert 'opennav_docking' not in packages


def test_request_ten_hz_changes_only_the_private_global_grid(files):
    from launch import LaunchContext
    from launch.actions import SetLaunchConfiguration

    context = LaunchContext()
    original = files[0].read_bytes()
    with onboard_nav.launch_description(*files, local_env(), grid_10hz=True) as description:
        for action in description.entities:
            if isinstance(action, SetLaunchConfiguration):
                action.execute(context)
        config = yaml.safe_load(Path(context.launch_configurations['params_file']).read_text())
        grid = config['global_costmap']['global_costmap']['ros__parameters']
        assert grid['update_frequency'] == grid['publish_frequency'] == 10.0
        assert config['local_costmap'] == yaml.safe_load(original)['local_costmap']
    assert files[0].read_bytes() == original


def test_f75_progress_changes_only_distance_and_rotation(files):
    config, _ = files
    original = config.read_bytes()
    default = onboard_nav.onboard_params(config, grid_10hz=True)
    f75 = onboard_nav.onboard_params(config, grid_10hz=True, f75_progress=True)
    controller = f75['controller_server']['ros__parameters']
    checker = controller['progress_checker']
    assert checker['plugin'] == 'nav2_controller::PoseProgressChecker'
    assert checker['movement_time_allowance'] == 10.0
    assert checker['required_movement_radius'] == 0.04
    assert checker['required_movement_angle'] == 0.25
    assert controller['FollowPath']['desired_linear_vel'] == 0.03
    assert controller['FollowPath']['rotate_to_heading_angular_vel'] == 0.10
    assert f75['velocity_smoother']['ros__parameters']['max_velocity'] == [0.03, 0., 0.10]
    # 정체 기준 이외의 모든 속도·시간·장애물 설정과 원본 파일은 동일하다.
    checker.update(required_movement_radius=0.08, required_movement_angle=0.5)
    assert f75 == default
    assert config.read_bytes() == original


@pytest.mark.parametrize('key,value', [
    ('topic', 'scan'), ('clearing', False), ('marking', False), ('data_type', 'PointCloud2'),
    ('observation_persistence', 0.1), ('inf_is_valid', True),
])
def test_requires_fresh_single_scan_without_infinite_returns(files, key, value):
    config, floor = files
    params = yaml.safe_load(config.read_text())
    grid = params['global_costmap']['global_costmap']['ros__parameters']
    grid['obstacle_layer']['scan'][key] = value
    config.write_text(yaml.safe_dump(params))
    with pytest.raises(ValueError), onboard_nav.launch_description(config, floor, local_env()):
        pass

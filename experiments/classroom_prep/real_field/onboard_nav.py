"""기체 내부의 지도 서버·AMCL과 도킹을 제외한 Nav2를 자동 활성화 없이 시작한다."""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from experiments.command_watchdog.continuous.live import field_sensors


def check_env(env):
    """#69와 같은 전용 도메인에서 원격 정적 피어와 토픽 재지정을 막는다."""
    if any(key in env for key in ('ROS_STATIC_PEERS', 'ROS_REMAP_ARGS', 'CYCLONEDDS_URI')):
        raise ValueError('기체 내부 전용 DDS 환경이 필요합니다.')
    field_sensors.check_env(env)
    if env['ROS_DOMAIN_ID'].startswith('0'):
        raise ValueError('ROS_DOMAIN_ID는 앞에 0이 없는 십진수여야 합니다.')


def onboard_params(path, *, grid_10hz=False, f75_progress=False):
    """D의 기본 실차 설정을 검사한 뒤 기체 전용 플러그인 두 개를 함께 적용한다."""
    from amr_navigation.real_params import check

    raw = path.read_text()
    config = yaml.safe_load(raw)
    if (not isinstance(config, dict) or '$(' in raw
            or any(not isinstance(k, str) or '/' in k or '*' in k for k in config)):
        raise ValueError('노드별로 확정한 실차 설정이 필요합니다.')
    check(config)
    if config['amcl']['ros__parameters'].get('set_initial_pose') is not False:
        raise ValueError('AMCL의 초기 위치 자동 지정을 끄세요.')

    # observed_obstacles.cpp의 onInitialize와 같은 관측 조건을 기동 전에 검사한다.
    grid = config['global_costmap']['global_costmap']['ros__parameters']
    layer = grid.get('obstacle_layer', {})
    scan = layer.get('scan', {})
    if (grid.get('global_frame') != 'map' or grid.get('rolling_window', False) is not False
            or grid.get('plugins', []).count('obstacle_layer') != 1
            or layer.get('plugin') != 'nav2_costmap_2d::ObstacleLayer'
            or layer.get('enabled') is not True or layer.get('observation_sources') != 'scan'
            or scan.get('topic') != '/scan' or scan.get('data_type') != 'LaserScan'
            or scan.get('marking') is not True or scan.get('clearing') is not True
            or scan.get('inf_is_valid', False) is not False
            or scan.get('observation_persistence', 0.0) != 0.0):
        raise ValueError('고정 지도와 단일 /scan 장애물 표시·제거 설정이 필요합니다.')

    controller = config['controller_server']['ros__parameters']
    if f75_progress:
        # D의 F75 접근→회전 조건. 기존 10초 정체 판정과 속도 제한은 유지한다.
        controller['progress_checker'].update(
            required_movement_radius=0.04, required_movement_angle=0.25)
        check(config)
    follow = controller['FollowPath']
    follow['plugin'] = 'moveit_field::LockedRPP'
    layer['plugin'] = 'moveit_field::ObservedObstacles'
    if grid_10hz:
        # 원본 스캔 나이는 0 이상 180ms 미만이어야 한다. 주기만으로 보장되지 않는다.
        grid.update(update_frequency=10.0, publish_frequency=10.0)
    return config


@contextmanager
def launch_description(params, map_file, env, *, grid_10hz=False, f75_progress=False):
    check_env(env)
    for path in (params, map_file):
        if not path.is_absolute() or not path.is_file():
            raise ValueError('실차 설정과 지도는 존재하는 파일의 절대 경로로 지정하세요.')

    config = onboard_params(params, grid_10hz=grid_10hz, f75_progress=f75_progress)
    with TemporaryDirectory(prefix='moveit_nav_') as folder:
        private = Path(folder) / 'onboard.yaml'
        private.write_text(yaml.safe_dump(config, sort_keys=False))
        yield _description(private, map_file)


def _description(params, map_file):
    from ament_index_python.packages import get_package_share_directory
    from amr_navigation.launch_variants import variant_launch_description
    from launch import LaunchDescription
    from launch.actions import IncludeLaunchDescription, SetLaunchConfiguration
    from launch.launch_description_sources import PythonLaunchDescriptionSource

    localization = (Path(get_package_share_directory('nav2_bringup'))
                    / 'launch/localization_launch.py')
    # D의 real_navigation.launch.py와 동일한 진입부를 사용한다.
    return LaunchDescription([
        SetLaunchConfiguration('params_file', str(params)),
        SetLaunchConfiguration('map', str(map_file)),
        SetLaunchConfiguration('docking', 'exclude'),
        SetLaunchConfiguration('use_sim_time', 'false'),
        SetLaunchConfiguration('autostart', 'false'),
        SetLaunchConfiguration('use_composition', 'False'),
        SetLaunchConfiguration('use_respawn', 'False'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(localization))),
        variant_launch_description(),
    ])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--params', type=Path, required=True, help='D의 실차용 설정 YAML 절대 경로')
    parser.add_argument('--map', type=Path, required=True, help='실측 지도 YAML 절대 경로')
    parser.add_argument('--grid-10hz', action='store_true',
                        help='전역 비용지도의 갱신·발행을 10Hz로 시험합니다. '
                             '기본값은 원본을 유지하며 1Hz로는 180ms 이내 연속 갱신이 불가능합니다.')
    parser.add_argument('--f75-progress', action='store_true',
                        help='F75 전용 거리·회전 정체 판정 기준 0.04m·0.25rad를 적용합니다.')
    args = parser.parse_args(argv)
    try:
        with launch_description(args.params, args.map, os.environ,
                                grid_10hz=args.grid_10hz,
                                f75_progress=args.f75_progress) as description:
            from launch import LaunchService
            service = LaunchService(argv=[])
            service.include_launch_description(description)
            return service.run()
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    raise SystemExit(main())

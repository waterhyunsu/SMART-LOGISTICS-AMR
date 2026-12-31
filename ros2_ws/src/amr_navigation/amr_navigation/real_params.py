"""Merge D's REAL Nav2 overrides into a private copy of Jazzy nav2_params.yaml.

Only static parameters are checked. Launch remaps, the live graph, the measured
footprint and the driver interlock must be verified separately before use.
"""
import argparse
import copy
import math
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
OVERRIDES = HERE.parent / 'config' / 'nav2_real_overrides.yaml'
if not OVERRIDES.is_file():
    from ament_index_python.packages import get_package_share_directory
    OVERRIDES = Path(get_package_share_directory('amr_navigation')) / 'config' / OVERRIDES.name

STAMPED_NODES = ('controller_server', 'behavior_server', 'velocity_smoother',
                 'collision_monitor', 'docking_server')
TREE = 'navigate_w_replanning_only_if_path_becomes_invalid.xml'
COSTMAPS = ('local_costmap', 'global_costmap')
# Offline continuous-drive envelope only. The field driver's stricter gates still apply.
GUARD_MAX_LINEAR, GUARD_MAX_ANGULAR = .03, .10


def _merge(base, extra):
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = copy.deepcopy(value)
    return base


def _walk(params):
    for node, body in params.items():
        if not isinstance(body, dict):
            continue
        # Jazzy costmaps are namespaced. Writing to a sibling ros__parameters
        # would leave the actual node's clock and radius unchanged.
        if node in COSTMAPS and node in body:
            if 'ros__parameters' in body:
                raise ValueError(f'{node}: ambiguous parameter scope')
            body = body[node]
        if isinstance(body, dict) and isinstance(body.get('ros__parameters'), dict):
            yield node, body['ros__parameters']


def build(base, overrides):
    """Return merged parameters without mutating the installed base or overrides."""
    if set(overrides) - {'nodes', 'common'}:
        raise ValueError('only nodes and common are supported, remaps require launch')
    params = copy.deepcopy(base)
    nodes = dict(_walk(params))
    for node, values in overrides['nodes'].items():
        if node not in nodes:
            raise ValueError(f'{node} missing from the base parameters')
        _merge(nodes[node], values)
    for values in nodes.values():
        values.update(overrides.get('common', {}))
    check(params)
    return params


def use_final_turn_tree(params, share):
    """Point NavigateToPose at the stock tree that replans only on a blocked path.

    The default tree replans at 1 Hz. Every new path clears RPP's and the goal
    checker's reached-position latch, so AMCL jitter around 5 cm can reverse the
    180 degree final turn. It also spins or backs up after a controller failure,
    outside the locked FollowPath controller.
    """
    tree = Path(share) / 'behavior_trees' / TREE
    if not tree.is_file():
        raise ValueError(f'behavior tree not found: {tree}')
    dict(_walk(params))['bt_navigator']['default_nav_to_pose_bt_xml'] = str(tree)
    return params


def _positive(value, limit=math.inf):
    return type(value) is float and math.isfinite(value) and 0 < value <= limit


def _velocity_vector(value):
    return (isinstance(value, list) and len(value) == 3
            and all(type(v) is float and math.isfinite(v) for v in value))


def _check_monitor(monitor):
    if (monitor.get('cmd_vel_in_topic'), monitor.get('cmd_vel_out_topic')) != (
            'cmd_vel_smoothed', 'cmd_vel'):
        raise ValueError('collision_monitor: must read cmd_vel_smoothed and write cmd_vel')
    scan = monitor.get('scan', {})
    approach = monitor.get('FootprintApproach', {})
    if (monitor.get('enabled', True) is not True
            or monitor.get('observation_sources') != ['scan']
            or scan.get('enabled') is not True or scan.get('type') != 'scan'
            or scan.get('topic') not in ('scan', '/scan')
            or not _positive(monitor.get('source_timeout'))
            or not _positive(scan.get('source_timeout', monitor.get('source_timeout')))
            or monitor.get('polygons') != ['FootprintApproach']
            or approach.get('enabled') is not True or approach.get('type') != 'polygon'
            or approach.get('action_type') != 'approach'
            or approach.get('footprint_topic') != '/local_costmap/published_footprint'
            or not _positive(approach.get('time_before_collision'))):
        raise ValueError('collision_monitor: expected scan and FootprintApproach settings')


def _check_velocities(nodes):
    smoother = nodes['velocity_smoother']
    high, low = smoother.get('max_velocity'), smoother.get('min_velocity')
    if (not _velocity_vector(high) or not _velocity_vector(low)
            or not 0 < high[0] <= GUARD_MAX_LINEAR or low[0] != 0.0
            or high[1] != 0.0 or low[1] != 0.0
            or not 0 < high[2] <= GUARD_MAX_ANGULAR
            or not -GUARD_MAX_ANGULAR <= low[2] < 0):
        raise ValueError('velocity_smoother: limits outside the forward-only guard range')
    if smoother.get('stamp_smoothed_velocity_with_smoothing_time') is not False:
        raise ValueError('velocity_smoother: keep the input stamp for tail classification')
    if not _positive(smoother.get('velocity_timeout'), .2):
        raise ValueError('velocity_smoother: velocity_timeout must be in (0, 0.2]')
    linear, angular = high[0], min(high[2], -low[2])
    controller = nodes['controller_server']
    follow = controller.get('FollowPath', {})
    if (controller.get('controller_plugins') != ['FollowPath']
            or follow.get('plugin') !=
            'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
            or follow.get('allow_reversing') is not False
            or follow.get('use_collision_detection') is not True):
        raise ValueError('controller_server: require RPP collision detection without reversing')
    speed = follow.get('desired_linear_vel')
    turn = follow.get('rotate_to_heading_angular_vel')
    if (not _positive(speed, linear) or not _positive(turn, angular)
            or not _positive(follow.get('regulated_linear_scaling_min_speed'), speed)
            or not _positive(follow.get('min_approach_linear_velocity'), speed)):
        raise ValueError('controller_server: invalid FollowPath speed limits')
    progress = controller.get('progress_checker', {})
    seconds = progress.get('movement_time_allowance')
    if (controller.get('progress_checker_plugins') != ['progress_checker']
            or progress.get('plugin') != 'nav2_controller::PoseProgressChecker'
            or not _positive(seconds)
            or not _positive(progress.get('required_movement_radius'), speed * seconds)
            or not _positive(progress.get('required_movement_angle'), turn * seconds)):
        raise ValueError('controller_server: unreachable progress_checker thresholds')
    # Slow approach hands over to in-place rotation with neither threshold met.
    # A false stall there ends FollowPath and locks the single-goal controller.
    if (progress['required_movement_radius'] / follow['min_approach_linear_velocity']
            + progress['required_movement_angle'] / turn) >= seconds:
        raise ValueError('controller_server: progress_checker can expire at the final turn')
    behavior = nodes['behavior_server']
    maximum = behavior.get('max_rotational_vel')
    if not _positive(maximum, angular) or not _positive(behavior.get('min_rotational_vel'), maximum):
        raise ValueError('behavior_server: invalid rotation limits')
    docking = nodes['docking_server']
    dock = docking.get('controller', {})
    if (docking.get('dock_backwards') is not False or dock.get('use_collision_detection') is not True
            or not _positive(dock.get('v_linear_max'), linear)
            or not _positive(dock.get('v_linear_min'), dock['v_linear_max'])
            or not _positive(dock.get('v_angular_max'), angular)):
        raise ValueError('docking_server: invalid collision or speed settings')


def check(params):
    """Raise unless the REAL invariants hold. Returns the list of checked nodes."""
    nodes = dict(_walk(params))
    for name in (*STAMPED_NODES, *COSTMAPS, 'planner_server', 'amcl'):
        if name not in nodes:
            raise ValueError(f'{name} missing from parameters')
    for name in STAMPED_NODES:
        if nodes[name].get('enable_stamped_cmd_vel') is not True:
            raise ValueError(f'{name}: enable_stamped_cmd_vel must be true')
    for name, values in nodes.items():
        if values.get('use_sim_time') is not False:
            raise ValueError(f'{name}: use_sim_time must be false')
    planner = nodes['planner_server']
    if planner.get('planner_plugins') != ['GridBased']:
        raise ValueError('planner_server: only GridBased is allowed')
    grid = planner.get('GridBased', {})
    if grid.get('plugin') != 'nav2_navfn_planner::NavfnPlanner' or grid.get('use_astar') is not False:
        raise ValueError('planner_server: GridBased must be NavFn with use_astar false')
    if (grid.get('allow_unknown') is not False
            or nodes['global_costmap'].get('track_unknown_space') is not True
            or type(grid.get('tolerance')) is not float or grid['tolerance'] != 0.0):
        raise ValueError('planner_server: require known cells and zero tolerance')
    _check_monitor(nodes['collision_monitor'])
    _check_velocities(nodes)
    return sorted(nodes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path, help='installed nav2_bringup params/nav2_params.yaml')
    parser.add_argument('output', type=Path, help='new file outside the repository')
    parser.add_argument('--overrides', type=Path, default=OVERRIDES)
    args = parser.parse_args()
    if any((directory / '.git').exists() for directory in args.output.resolve().parents):
        raise SystemExit('write the generated REAL parameters outside the repository')
    merged = build(yaml.safe_load(args.base.read_text()), yaml.safe_load(args.overrides.read_text()))
    # The tree path is absolute. Generate on the machine that runs Nav2.
    from ament_index_python.packages import get_package_share_directory
    use_final_turn_tree(merged, get_package_share_directory('nav2_bt_navigator'))
    with args.output.open('x') as out:
        yaml.safe_dump(merged, out, sort_keys=False)
    print(args.output)
    print('Parameters only. Verify docking_server cmd_vel -> cmd_vel_nav in launch separately.')


if __name__ == '__main__':
    main()

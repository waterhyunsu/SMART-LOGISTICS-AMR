"""Merge D's REAL Nav2 overrides into an installed nav2_params.yaml. No ROS imports.

The result is a new parameter file in a private folder. Nothing in the shared
SIM configuration or on the robot changes. Checks fail closed so that a
mismatched velocity type or planner cannot reach the robot by accident.
"""
import argparse
import copy
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
OVERRIDES = HERE.parent / 'config' / 'nav2_real_overrides.yaml'
STAMPED_NODES = ('controller_server', 'behavior_server', 'velocity_smoother',
                 'collision_monitor', 'docking_server')
# Never above the SIM guard limits; C's driver limits always take precedence.
GUARD_MAX_LINEAR, GUARD_MAX_ANGULAR = .16, .60


def _merge(base, extra):
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = copy.deepcopy(value)
    return base


def _walk(params):
    for node, body in params.items():
        if isinstance(body, dict) and isinstance(body.get('ros__parameters'), dict):
            yield node, body['ros__parameters']


def build(base, overrides):
    """Return merged parameters. ``base`` is the installed nav2_params.yaml dict."""
    params = copy.deepcopy(base)
    for node, values in overrides['nodes'].items():
        if node not in params:
            raise ValueError(f'{node} missing from the base parameters')
        _merge(params[node].setdefault('ros__parameters', {}), values)
    for _, values in _walk(params):
        values.update(overrides.get('common', {}))
    check(params)
    return params


def check(params):
    """Raise unless the REAL invariants hold. Returns the list of checked nodes."""
    nodes = dict(_walk(params))
    problems = []
    for name in STAMPED_NODES:
        if nodes.get(name, {}).get('enable_stamped_cmd_vel') is not True:
            problems.append(f'{name}: enable_stamped_cmd_vel must be true')
    for name, values in nodes.items():
        if values.get('use_sim_time') is not False:
            problems.append(f'{name}: use_sim_time must be false')
    planner = nodes.get('planner_server', {})
    if planner.get('planner_plugins') != ['GridBased']:
        problems.append('planner_server: only GridBased is allowed')
    grid = planner.get('GridBased', {})
    if grid.get('plugin') != 'nav2_navfn_planner::NavfnPlanner' or grid.get('use_astar') is not False:
        problems.append('planner_server: GridBased must be NavFn with use_astar false')
    smoother = nodes.get('velocity_smoother', {})
    high, low = smoother.get('max_velocity', [None] * 3), smoother.get('min_velocity', [None] * 3)
    if (not all(isinstance(x, (int, float)) for x in (*high, *low))
            or high[0] > GUARD_MAX_LINEAR or abs(high[2]) > GUARD_MAX_ANGULAR
            or abs(low[2]) > GUARD_MAX_ANGULAR or low[0] < 0 or high[1] or low[1]):
        problems.append('velocity_smoother: limits outside the forward-only guard range')
    if smoother.get('stamp_smoothed_velocity_with_smoothing_time') is not False:
        problems.append('velocity_smoother: keep the input stamp for tail classification')
    monitor = nodes.get('collision_monitor', {})
    if (monitor.get('cmd_vel_in_topic'), monitor.get('cmd_vel_out_topic')) != (
            'cmd_vel_smoothed', 'cmd_vel'):
        problems.append('collision_monitor: must read cmd_vel_smoothed and write cmd_vel')
    follow = nodes.get('controller_server', {}).get('FollowPath', {})
    if follow.get('allow_reversing') is not False:
        problems.append('controller_server: reversing must stay disabled')
    if problems:
        raise ValueError('; '.join(problems))
    return sorted(nodes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path, help='installed nav2_bringup params/nav2_params.yaml')
    parser.add_argument('output', type=Path, help='new file outside the repository')
    parser.add_argument('--overrides', type=Path, default=OVERRIDES)
    args = parser.parse_args()
    repo = HERE.parents[3]
    if args.output.resolve().is_relative_to(repo):
        raise SystemExit('write the generated REAL parameters outside the repository')
    merged = build(yaml.safe_load(args.base.read_text()), yaml.safe_load(args.overrides.read_text()))
    with args.output.open('x') as out:
        yaml.safe_dump(merged, out, sort_keys=False)
    print(args.output)


if __name__ == '__main__':
    main()

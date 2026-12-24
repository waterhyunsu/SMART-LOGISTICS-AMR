"""REAL Nav2 override invariants. A synthetic base stands in for nav2_params.yaml."""
import copy

import pytest
import yaml

from amr_navigation import real_params

NODES = ('controller_server', 'behavior_server', 'velocity_smoother', 'collision_monitor',
         'docking_server', 'planner_server', 'amcl', 'local_costmap', 'global_costmap',
         'bt_navigator')


@pytest.fixture
def base():
    params = {name: {'ros__parameters': {'use_sim_time': True}} for name in NODES}
    controller = params['controller_server']['ros__parameters']
    controller['FollowPath'] = {'plugin': 'dwb_core::DWBLocalPlanner', 'max_vel_x': .26}
    controller['general_goal_checker'] = {'plugin': 'nav2_controller::SimpleGoalChecker'}
    params['planner_server']['ros__parameters']['GridBased'] = {'plugin': 'x', 'use_astar': True}
    return params


@pytest.fixture
def overrides():
    return yaml.safe_load(real_params.OVERRIDES.read_text())


def test_shipped_overrides_pass_every_invariant(base, overrides):
    merged = real_params.build(base, overrides)
    nodes = {n: merged[n]['ros__parameters'] for n in NODES}
    assert all(nodes[n]['enable_stamped_cmd_vel'] is True for n in real_params.STAMPED_NODES)
    assert all(v['use_sim_time'] is False for v in nodes.values())
    follow = nodes['controller_server']['FollowPath']
    assert follow['plugin'].endswith('RegulatedPurePursuitController')
    # Replaced keys from the base stay only where the override did not set them.
    assert 'max_vel_x' in follow
    assert nodes['planner_server']['GridBased']['use_astar'] is False
    assert nodes['controller_server']['progress_checker']['plugin'] == \
        'nav2_controller::PoseProgressChecker'
    assert base['planner_server']['ros__parameters']['GridBased']['use_astar'] is True


@pytest.mark.parametrize('path,value,message', [
    (('velocity_smoother', 'enable_stamped_cmd_vel'), False, 'enable_stamped'),
    (('velocity_smoother', 'max_velocity'), [.30, 0., .4], 'limits'),
    (('velocity_smoother', 'min_velocity'), [-.1, 0., -.4], 'limits'),
    (('velocity_smoother', 'stamp_smoothed_velocity_with_smoothing_time'), True, 'stamp'),
    (('planner_server', 'GridBased', 'use_astar'), True, 'use_astar'),
    (('collision_monitor', 'cmd_vel_out_topic'), '/guard_sim/checked', 'collision_monitor'),
    (('controller_server', 'FollowPath', 'allow_reversing'), True, 'reversing'),
])
def test_unsafe_changes_fail_closed(base, overrides, path, value, message):
    changed = copy.deepcopy(overrides)
    target = changed['nodes']
    for key in path[:-1]:
        target = target[key]
    target[path[-1]] = value
    with pytest.raises(ValueError, match=message):
        real_params.build(base, changed)


def test_sim_time_cannot_survive(base, overrides):
    merged = real_params.build(base, overrides)
    merged['amcl']['ros__parameters']['use_sim_time'] = True
    with pytest.raises(ValueError, match='use_sim_time'):
        real_params.check(merged)


def test_missing_node_rejected(base, overrides):
    del base['docking_server']
    with pytest.raises(ValueError, match='docking_server'):
        real_params.build(base, overrides)

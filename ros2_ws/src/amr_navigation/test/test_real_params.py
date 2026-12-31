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
    params['collision_monitor']['ros__parameters'].update({
        'observation_sources': ['scan'],
        'source_timeout': 1.0,
        'scan': {'type': 'scan', 'enabled': True, 'topic': 'scan'},
        'polygons': ['FootprintApproach'],
        'FootprintApproach': {
            'enabled': True, 'type': 'polygon', 'action_type': 'approach',
            'footprint_topic': '/local_costmap/published_footprint', 'time_before_collision': 1.2,
        },
    })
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
    (('controller_server', 'FollowPath', 'use_collision_detection'), False, 'collision'),
    (('controller_server', 'controller_plugins'), ['Other'], 'controller_server'),
    (('controller_server', 'FollowPath', 'desired_linear_vel'), .12, 'speed'),
    (('controller_server', 'FollowPath', 'rotate_to_heading_angular_vel'), .4, 'speed'),
    (('controller_server', 'FollowPath', 'min_approach_linear_velocity'), .04, 'speed'),
    (('controller_server', 'progress_checker', 'required_movement_radius'), .5, 'progress'),
    (('controller_server', 'progress_checker', 'required_movement_radius'), .08, 'final turn'),
    (('controller_server', 'progress_checker', 'required_movement_angle'), .7, 'final turn'),
    (('planner_server', 'GridBased', 'allow_unknown'), True, 'known cells'),
    (('global_costmap', 'track_unknown_space'), False, 'known cells'),
    (('planner_server', 'GridBased', 'tolerance'), .5, 'tolerance'),
    (('planner_server', 'GridBased', 'tolerance'), False, 'tolerance'),
    (('behavior_server', 'max_rotational_vel'), .4, 'limits'),
    (('docking_server', 'controller', 'v_linear_max'), .15, 'docking'),
    (('docking_server', 'controller', 'v_angular_max'), .4, 'docking'),
    (('docking_server', 'controller', 'use_collision_detection'), False, 'docking'),
    (('velocity_smoother', 'velocity_timeout'), 0.0, 'timeout'),
    (('velocity_smoother', 'max_velocity'), [.03, 0., .11], 'limits'),
    (('velocity_smoother', 'min_velocity'), [0., 0., -.11], 'limits'),
    (('velocity_smoother', 'min_velocity'), [0., 0., .10], 'limits'),
    (('velocity_smoother', 'max_velocity'), [-.03, 0., .10], 'limits'),
    (('velocity_smoother', 'max_velocity'), [float('nan'), 0., .10], 'limits'),
    (('velocity_smoother', 'min_velocity'), [0., 0., float('-inf')], 'limits'),
    (('velocity_smoother', 'min_velocity'), [0., False, -.10], 'limits'),
    (('velocity_smoother', 'min_velocity'), [0.], 'limits'),
    (('velocity_smoother', 'min_velocity'), None, 'limits'),
    (('collision_monitor', 'enabled'), False, 'collision_monitor'),
    (('collision_monitor', 'scan'), {'enabled': False}, 'collision_monitor'),
    (('collision_monitor', 'source_timeout'), 0.0, 'collision_monitor'),
    (('collision_monitor', 'scan'), {'source_timeout': 0.0}, 'collision_monitor'),
    (('collision_monitor', 'observation_sources'), [], 'collision_monitor'),
    (('collision_monitor', 'polygons'), [], 'collision_monitor'),
    (('collision_monitor', 'FootprintApproach'), {'enabled': False}, 'collision_monitor'),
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


def test_jazzy_costmap_scopes(base, overrides):
    for name in real_params.COSTMAPS:
        base[name] = {name: base[name]}
        base[name][name]['ros__parameters']['robot_radius'] = 0.1
    merged = real_params.build(base, overrides)
    for name in real_params.COSTMAPS:
        assert 'ros__parameters' not in merged[name]
        body = merged[name][name]['ros__parameters']
        assert body['robot_radius'] == .22 and body['use_sim_time'] is False
    merged['local_costmap']['ros__parameters'] = {}
    with pytest.raises(ValueError, match='ambiguous'):
        real_params.check(merged)


def test_cannot_silently_ignore_launch_remaps(base, overrides):
    overrides['remaps'] = {'docking_server': {'cmd_vel': 'cmd_vel_nav'}}
    with pytest.raises(ValueError, match='remaps require launch'):
        real_params.build(base, overrides)


def test_final_turn_tree_must_exist_on_this_machine(base, overrides, tmp_path):
    merged = real_params.build(base, overrides)
    with pytest.raises(ValueError, match='not found'):
        real_params.use_final_turn_tree(merged, tmp_path)
    tree = tmp_path / 'behavior_trees' / real_params.TREE
    tree.parent.mkdir()
    tree.write_text('<root/>')
    real_params.use_final_turn_tree(merged, tmp_path)
    assert merged['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] == str(tree)

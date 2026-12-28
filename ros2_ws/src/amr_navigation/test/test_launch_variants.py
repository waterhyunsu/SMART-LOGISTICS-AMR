"""Docking strip on a Jazzy-shaped navigation_launch.py. No ROS needed."""
import ast

import pytest

from amr_navigation.launch_variants import strip_docking

SOURCE = '''
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    lifecycle_nodes = ['controller_server', 'smoother_server', 'planner_server', 'route_server',
                       'behavior_server', 'velocity_smoother', 'collision_monitor',
                       'bt_navigator', 'waypoint_follower', 'docking_server']
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    load_nodes = GroupAction(actions=[
        Node(package='nav2_controller', executable='controller_server',
             remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             remappings=remappings),
        Node(package='opennav_docking', executable='opennav_docking', name='docking_server',
             remappings=remappings),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             parameters=[{'node_names': lifecycle_nodes}]),
    ])
    load_composable_nodes = LoadComposableNodes(composable_node_descriptions=[
        ComposableNode(package='nav2_controller', plugin='nav2_controller::ControllerServer'),
        ComposableNode(package='opennav_docking', plugin='opennav_docking::DockingServer',
                       name='docking_server'),
    ])
    return LaunchDescription([load_nodes, load_composable_nodes])
'''


def calls(text, package):
    return [n for n in ast.walk(ast.parse(text)) if isinstance(n, ast.Call)
            and any(k.arg == 'package' and getattr(k.value, 'value', None) == package
                    for k in n.keywords)]


def test_strip_removes_node_composable_and_lifecycle_entry():
    out = strip_docking(SOURCE)
    assert not calls(out, 'opennav_docking')
    assert 'docking_server' not in out
    assert len(calls(out, 'nav2_controller')) == 2 and len(calls(out, 'nav2_collision_monitor')) == 1
    lifecycle = next(n for n in ast.walk(ast.parse(out))
                     if isinstance(n, ast.Assign) and n.targets[0].id == 'lifecycle_nodes')
    assert [e.value for e in lifecycle.value.elts][-1] == 'waypoint_follower'
    compile(out, 'out', 'exec')


@pytest.mark.parametrize('broken', [
    SOURCE.replace("package='opennav_docking', executable", "package='other', executable"),
    SOURCE.replace(", 'docking_server']", "]"),
    SOURCE.replace("    ])\n    load_composable", "        Node(package='opennav_docking'),\n    ])\n    load_composable"),
])
def test_unexpected_layout_is_refused(broken):
    with pytest.raises(ValueError):
        strip_docking(broken)

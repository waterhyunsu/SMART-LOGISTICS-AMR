"""Docking-server options for the stock Jazzy navigation launch. [초안-팀합의필요]

The stock ``nav2_bringup/launch/navigation_launch.py`` remaps ``cmd_vel`` to
``cmd_vel_nav`` for the controller, behavior server and velocity smoother, but
not for ``docking_server``. Docking output therefore reaches ``/cmd_vel``
directly and skips the smoother and collision monitor.

Two options, both built from the installed file so nothing is copied by hand:

- ``remap``: include the stock file with a node-scoped
  ``docking_server:cmd_vel -> cmd_vel_nav`` remap (the same rule the guard SIM
  uses). Docking stays available and its output passes through both nodes.
- ``exclude``: a transformed copy of the stock file without the docking node
  and without ``docking_server`` in the lifecycle manager's node list.

Nothing here changes parameters, other launch files or the robot.
"""
import ast
from pathlib import Path

DOCK_PACKAGE = 'opennav_docking'
DOCK_NAME = 'docking_server'
DOCK_REMAP = ('docking_server:cmd_vel', 'cmd_vel_nav')
MODES = ('remap', 'exclude')


def _is_dock_call(node):
    if not isinstance(node, ast.Call):
        return False
    name = getattr(node.func, 'id', getattr(node.func, 'attr', ''))
    if name not in ('Node', 'ComposableNode'):
        return False
    return any(k.arg == 'package' and isinstance(k.value, ast.Constant)
               and k.value.value == DOCK_PACKAGE for k in node.keywords)


class _Strip(ast.NodeTransformer):
    def __init__(self):
        self.calls = {'Node': 0, 'ComposableNode': 0}
        self.names = 0

    def _filter(self, node):
        self.generic_visit(node)
        kept = []
        for item in node.elts:
            if _is_dock_call(item):
                self.calls[getattr(item.func, 'id', getattr(item.func, 'attr', ''))] += 1
                continue
            if isinstance(item, ast.Constant) and item.value == DOCK_NAME:
                self.names += 1
                continue
            kept.append(item)
        node.elts = kept
        return node

    visit_List = _filter
    visit_Tuple = _filter


def strip_docking(source):
    """Return ``source`` without the docking node and lifecycle entry.

    Refuses unless exactly one plain Node, at most one ComposableNode and at
    least one lifecycle name were removed, and no other docking reference stays.
    """
    tree = ast.parse(source)
    strip = _Strip()
    tree = strip.visit(tree)
    if strip.calls['Node'] != 1 or strip.calls['ComposableNode'] > 1 or strip.names < 1:
        raise ValueError(f'unexpected navigation_launch layout: removed {strip.calls} '
                         f'and {strip.names} lifecycle names')
    out = ast.unparse(ast.fix_missing_locations(tree))
    left = [n for n in ast.walk(ast.parse(out))
            if isinstance(n, ast.Constant) and n.value in (DOCK_PACKAGE, DOCK_NAME)]
    if left:
        raise ValueError('docking references remain after stripping')
    return out + '\n'


def stock_launch():
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('nav2_bringup')) / 'launch' / 'navigation_launch.py'


def variant_launch_description():
    """LaunchDescription selecting ``docking:=remap|exclude`` (default remap)."""
    import tempfile
    from launch import LaunchDescription
    from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                                OpaqueFunction)
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import SetRemap

    def select(context):
        mode = LaunchConfiguration('docking').perform(context)
        if mode not in MODES:
            raise ValueError(f'docking must be one of {MODES}, got {mode!r}')
        if LaunchConfiguration('use_composition', default='False').perform(context) \
                .lower() in ('true', '1'):
            raise ValueError('use_composition:=False only; the graph check covers plain nodes')
        source = stock_launch()
        if mode == 'remap':
            return [GroupAction(actions=[
                SetRemap(src=DOCK_REMAP[0], dst=DOCK_REMAP[1]),
                IncludeLaunchDescription(PythonLaunchDescriptionSource(str(source)))])]
        folder = Path(tempfile.mkdtemp(prefix='amr_nav_nodock_'))
        target = folder / 'navigation_no_docking.launch.py'
        target.write_text(strip_docking(source.read_text()))
        target.chmod(0o600)
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(target)))]

    return LaunchDescription([
        DeclareLaunchArgument('docking', default_value='remap',
                              description='remap: docking via cmd_vel_nav, exclude: no docking'),
        OpaqueFunction(function=select),
    ])


def main(argv=None):
    """Write the exclude variant for review: SRC OUT."""
    import argparse
    parser = argparse.ArgumentParser(description=main.__doc__)
    parser.add_argument('source', nargs='?', help='default: installed navigation_launch.py')
    parser.add_argument('out')
    a = parser.parse_args(argv)
    src = Path(a.source) if a.source else stock_launch()
    out = Path(a.out)
    out.write_text(strip_docking(src.read_text()))
    print(f'{out}: docking node and lifecycle entry removed from {src}')


if __name__ == '__main__':
    main()

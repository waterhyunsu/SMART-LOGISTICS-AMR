"""Bind the stationary HOME and local Nav2 writers once, ahead of device ownership."""
import os
from pathlib import Path

from experiments.nav2_guard_sim.locked_rpp.amcl_updates import f75_amcl_updates

from .direct_clock import ONBOARD_ECHO, ONBOARD_REPLY
from .direct_feed import AMCL, GRID
from .direct_owner import run_onboard_leg
from .onboard_home import capture_pair
from .onboard_nav import check_env
from .peer_nav import NAV, pins
from .plan_request import ACTION

PLAN_STATUS = ACTION + '/_action/status'
TOPICS = {**NAV, **ONBOARD_ECHO,
          AMCL: ('amcl', 'geometry_msgs/msg/PoseWithCovarianceStamped'),
          '/map': ('map_server', 'nav_msgs/msg/OccupancyGrid'),
          '/plan': ('planner_server', 'nav_msgs/msg/Path'),
          PLAN_STATUS: ('planner_server', 'action_msgs/msg/GoalStatusArray')}


def _writers(node):
    check_env(os.environ)
    if node.count_publishers('/clock') or any(
            node.resolve_topic_name(t) != t for t in (*TOPICS, GRID)):
        raise ValueError('unexpected clock or remapped Nav2 topic')
    ids = dict(zip(TOPICS, map(bytes.fromhex, pins(node, TOPICS)), strict=True))
    grid, = node.get_publishers_info_by_topic(GRID)
    gid = bytes(grid.endpoint_gid)
    if ((grid.node_namespace, grid.node_name, grid.topic_type)
            != ('/global_costmap', 'global_costmap', 'nav_msgs/msg/OccupancyGrid')
            or len(gid) != 16 or not any(gid) or gid in ids.values()):
        raise ValueError('unexpected observed grid source')
    return {**ids, GRID: gid}


def prepare_trip(node, map_yaml, seed, *, started_ns, radius_m, reader, directory):
    """Call while stationary with localization active. Return a one-leg function.

    Release the parked sensor owner before calling the function. Each call
    requires independent destination selection, stop evidence and field consent.
    The same frozen pair and private ledger are retained for the return leg.
    """
    directory = Path(directory).resolve(strict=True)
    writers = _writers(node)
    with f75_amcl_updates(node):
        pair, pose = capture_pair(node, map_yaml, seed, started_ns=started_ns,
                                  radius_m=radius_m, reader=reader)
    if pose != writers[AMCL] or _writers(node) != writers:
        raise ValueError('Nav2 sources changed during HOME capture')

    arrival = None

    def run_one(executable, *, drive, evidence, relay_files=None, laser_offset_m=None,
                return_after_reload=False):
        nonlocal arrival
        from .previous_goal import previous_f75
        current = _writers(node)
        if return_after_reload is True:
            # Restarting the LDS after F75 requires a fresh observation layer.
            # Keep the map, AMCL, control, navigation status and clock pinned.
            changed = {key for key in writers if current[key] != writers[key]}
            if (not arrival or previous_f75(directory, pair.revision) != arrival
                    or GRID not in changed or not changed <= {GRID, '/plan', PLAN_STATUS}):
                raise ValueError('unconfirmed F75 arrival or unexpected Nav2 restart')
            pair.load(pair.revision)
        elif return_after_reload is not False or current != writers:
            raise ValueError('Nav2 sources changed after HOME capture')
        result = run_onboard_leg(
            node, executable, pair, directory=directory, drive=drive, evidence=evidence,
            peer_gids=tuple(current[t] for t in NAV), pose_gid=pose,
            map_gid=current['/map'], grid_gid=current[GRID],
            planner_gid=current['/plan'], planner_status_gid=current[PLAN_STATUS],
            echo_gid=current[ONBOARD_REPLY], relay_files=relay_files,
            laser_offset_m=laser_offset_m, expected_arrival=arrival)
        arrival = result
        return result

    return run_one

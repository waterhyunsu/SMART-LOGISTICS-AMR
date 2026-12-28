"""Opt-in loopback A server with one ledger, synthetic logistics and an isolated D.

Use run_unified_mock.sh. No real commands, ROS endpoints, map files or robot
addresses are accepted from clients or the shell.
"""
import argparse
import asyncio
from contextlib import ExitStack, closing, contextmanager, suppress
from functools import partial
import logging
import math
from time import monotonic
from uuid import uuid4

from aiohttp import web

from .isolation import require_isolation


COUNTS = web.AppKey('mock_counts', dict)
SCENARIOS = ('arrive', 'hold', 'lost-result')


def order_points(points, stops):
    """Keep the original E order IDs in the two-stop compatibility fixture."""
    ids = ({'HOME': 'HOME', 'PICKUP_1': 'S1', 'DROP_1': 'G1'}
           if len(stops) == 2 else {key: key for key in stops})
    return {k: dict(points[v], id=k) for k, v in ids.items()}


@contextmanager
def unified_app(database, *, scenario='arrive', delay=3., result_timeout=30., classroom=False):
    """Own the isolated ROS context for exactly one aiohttp application lifetime."""
    require_isolation()
    if scenario not in SCENARIOS or not math.isfinite(delay) or delay <= 0:
        raise ValueError('invalid MOCK scenario or duration')

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions

    from amr_navigation.gate1_mock import DNavigationNode
    from amr_navigation.motion_owner import MotionOwner
    from amr_navigation.no_load_cancel import CancelableDispatcher
    from mission_manager.navigation_commands import Conditions
    from mission_manager.navigation_http import make_app
    from mission_manager.no_load_bridge import NoLoadBridge
    from experiments.classroom_prep.map.check_map import inspect_files
    from experiments.classroom_prep.map.prepare_pair import SIM
    from experiments.classroom_prep.map.reconcile import map_revision
    from experiments.classroom_prep.operator.combined_mock import logistics_routes
    from .synthetic_motion import SyntheticMotion

    if rclpy.ok():
        raise RuntimeError('start the isolated MOCK in a fresh process')
    path = SIM / 'waypoints.yaml'
    files, points, *_ = inspect_files(SIM / 'maps/board_detour.yaml', path)
    revision = map_revision(files['sha256'])
    counts = dict(sends=0, cancels=0, dropped=0)

    class CheckedDispatcher(CancelableDispatcher):
        def ready_for(self, goal):
            ready, reason = super().ready_for(goal)
            if not ready:
                return ready, reason
            if (not motion.stopped or goal.waypoint_id not in expected
                    or not bridge.permits_dispatch(goal, loaded_revision)):
                return False, 'missing current A reservation or map match'
            return True, 'ok'

    class FixtureD(DNavigationNode):
        def _on_event(self, ticket, event, detail, err):
            if scenario == 'lost-result' and event == 'SUCCEEDED':
                # Only the terminal report disappears. D and odom remain healthy.
                counts['dropped'] += 1
                return
            super()._on_event(ticket, event, detail, err)

    with ExitStack() as stack:
        rclpy.init(args=['unified_mock', '--ros-args', '-r', '__ns:=/ad_' + uuid4().hex,
                          '-p', 'waypoints_file:=' + str(path)],
                   signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        executor = SingleThreadedExecutor()

        def add(node):
            stack.callback(node.destroy_node)
            executor.add_node(node)
            stack.callback(executor.remove_node, node)
            return node

        owner = MotionOwner()
        d = add(FixtureD(dispatcher_type=partial(CheckedDispatcher, controller_idle=owner.idle)))
        stops = ('S1', 'S2', 'G1', 'G2', 'HOME') if classroom else ('S1', 'HOME')
        expected = {key: tuple(points[key][k] for k in ('x', 'y', 'yaw')) for key in stops}
        loaded_revision = map_revision(inspect_files(SIM / 'maps/board_detour.yaml', path)[0]['sha256'])

        def aligned():
            return revision == loaded_revision and all(
                d.waypoints.get(key) == d.disp.waypoints.get(key) == pose
                for key, pose in expected.items())

        if not aligned():
            raise ValueError('A and D MOCK maps or waypoints differ')
        motion = add(SyntheticMotion(owner, expected['HOME'], counts,
                                     delay=None if scenario == 'hold' else delay))
        node = add(Node('a_unified_mock'))
        healthy = True

        def sample():
            ready = (healthy and aligned() and d.report_cli.service_is_ready()
                     and d.disp.nav2_ready()[0])
            return Conditions(stamp=motion.observed, pose=motion.pose, map_revision=revision,
                              waypoints=stops,
                              hardware=True, approved=healthy, navigation=ready,
                              stopped=motion.stopped)

        bridge = stack.enter_context(closing(NoLoadBridge(
            node, database, sample, revision, result_timeout=result_timeout)))
        stack.callback(executor.shutdown, timeout_sec=1.)
        app = make_app(bridge.commands)
        orders = order_points(points, stops)
        logistics_routes(points=orders)(app, bridge.commands, motion, expected)
        app[COUNTS] = counts

        async def spin():
            nonlocal healthy
            try:
                while rclpy.ok():
                    # Same thread as HTTP. A ledger callbacks must never interleave.
                    executor.spin_once(timeout_sec=0.)
                    await asyncio.sleep(.002)
            except Exception:
                logging.getLogger(__name__).exception('MOCK executor stopped')
            finally:
                healthy = False
                # Latch a held navigation command even without an HTTP reader.
                bridge.commands.context()

        async def serve(app):
            task = asyncio.create_task(spin())
            try:
                # HTTP readiness must not race initial local ROS discovery.
                # Reopened ledgers can be blocked indefinitely; wait only for
                # the transport, never for authorization or a free slot.
                async with asyncio.timeout(8):
                    while not (bridge.services_ready() and sample().ready(monotonic())):
                        await asyncio.sleep(.02)
                yield
            finally:
                task.cancel()
                with suppress(asyncio.CancelledError):
                    await task

        app.cleanup_ctx.append(serve)
        yield app


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--database', required=True, help='dedicated A MOCK ledger')
    parser.add_argument('--scenario', choices=SCENARIOS, default='arrive')
    parser.add_argument('--classroom', action='store_true', help='five synthetic classroom stops')
    args = parser.parse_args()
    with unified_app(args.database, scenario=args.scenario, classroom=args.classroom) as app:
        web.run_app(app, host='127.0.0.1', port=18766)


if __name__ == '__main__':
    main()

"""HTTP → A → D → Jazzy cancellation, without a physical or Gazebo target."""
import asyncio
from contextlib import ExitStack, closing
from functools import partial
from time import monotonic
from uuid import uuid4

import pytest


@pytest.mark.parametrize('mode', ['stopped', 'controller_busy', 'no_odom', 'two_sources',
                                  'arrival', 'empty_cancel_list'])
def test_no_load_cancel(isolated_mock, tmp_path, mode):
    from aiohttp.test_utils import TestClient, TestServer
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.task import Future
    from action_msgs.msg import GoalStatus
    from rclpy.action import CancelResponse
    from nav_msgs.msg import Odometry
    from nav2_msgs.action import NavigateToPose

    from amr_navigation.gate1_mock import DNavigationNode, MockNav2Server, uuid_hex
    from amr_navigation.motion_owner import MotionOwner
    from amr_navigation.no_load_cancel import CancelableDispatcher
    from mission_manager.no_load_bridge import NoLoadBridge
    from mission_manager.navigation_commands import Conditions
    from mission_manager.navigation_http import make_app

    from experiments.classroom_prep.map.check_map import inspect_files
    from experiments.classroom_prep.map.prepare_pair import SIM
    from experiments.classroom_prep.map.reconcile import map_revision

    path = SIM / 'waypoints.yaml'
    meta = SIM / 'maps/board_detour.yaml'
    revision = map_revision(inspect_files(meta, path)[0]['sha256'])
    cancels, done, owner = [], set(), MotionOwner()
    child, launched = uuid4().hex, []

    class CancellableAction(MockNav2Server):
        async def execute(self, handle):
            # Yield to the executor so that the action can actually be canceled.
            gid = uuid_hex(handle.goal_id.uuid)
            assert owner.send(gid, child, lambda: launched.append(child))
            self.action_handle = handle
            self.release = Future()
            await self.release
            if mode in ('arrival', 'empty_cancel_list'):
                assert owner.finish(gid, child, GoalStatus.STATUS_SUCCEEDED)
                handle.succeed()
            else:
                assert handle.is_cancel_requested
                handle.canceled()
            done.add(gid)
            return NavigateToPose.Result()

        def on_cancel(self, handle):
            cancels.append(uuid_hex(handle.goal_id.uuid))
            if mode == 'empty_cancel_list':
                return CancelResponse.REJECT
            owner.seal(uuid_hex(handle.goal_id.uuid))
            return super().on_cancel(handle)

    with ExitStack() as stack:
        assert not rclpy.ok()
        rclpy.init(args=['cancel_mock', '--ros-args', '-r', '__ns:=/cancel_' + uuid4().hex,
                          '-p', 'waypoints_file:=' + str(path)])
        stack.callback(rclpy.try_shutdown)
        executor = SingleThreadedExecutor()

        def add(node):
            stack.callback(node.destroy_node)
            executor.add_node(node)
            stack.callback(executor.remove_node, node)
            return node

        server = add(CancellableAction())
        d = add(DNavigationNode(dispatcher_type=partial(
            CancelableDispatcher, controller_idle=owner.idle)))
        a = add(Node('a_no_load_mock'))
        sensor = add(Node('odom_fixture'))
        publisher = sensor.create_publisher(Odometry, 'odom', 10)
        if mode == 'two_sources':
            sensor.create_publisher(Odometry, 'odom', 10)

        def sample():
            return Conditions(stamp=monotonic(), map_revision=revision, pose=d.waypoints['HOME'],
                              hardware=True, approved=True, navigation=d.disp.nav2_ready()[0],
                              stopped=not launched or bool(done))

        bridge = stack.enter_context(closing(NoLoadBridge(
            a, tmp_path / 'a.sqlite', sample, revision, timeout=3.8)))
        stack.callback(executor.shutdown)

        def until(predicate):
            end = monotonic() + 8
            while not predicate():
                if monotonic() > end:
                    pytest.fail(f'timeout: {cancels=} {done=} {bridge.commands.context()}')
                executor.spin_once(timeout_sec=.02)

        def publish():
            if mode != 'no_odom':
                msg = Odometry()
                msg.header.frame_id = 'odom'
                msg.child_frame_id = 'base_footprint'
                msg.header.stamp = sensor.get_clock().now().to_msg()
                msg.pose.pose.orientation.w = 1.
                publisher.publish(msg)

        sensor.create_timer(.05, publish)
        until(lambda: bridge.services_ready() and d.report_cli.service_is_ready()
              and d.disp.nav2_ready()[0])

        async def run(http):
            url = '/v1/navigation/commands'
            payload = dict(command_id='run01', waypoint_id='S1', map_revision=revision)
            async with http.post(url, json=payload) as res:
                receipt = await res.json()
                assert receipt['state'] == 'ACCEPTED'
            gid = receipt['goal_uuid']
            cancel_url = url + '/run01/cancel'
            # No goal handle yet. Never cancel a future or unrelated goal.
            async with http.post(cancel_url) as res:
                assert res.status == 409 and (await res.json())['reason'] == 'cancel_unavailable'
            until(lambda: bridge.commands.context()['can_cancel']
                  and hasattr(server, 'action_handle'))
            if mode == 'arrival':
                # D has the final result, but A has not yet consumed the report.
                server.release.set_result(None)
                until(lambda: d.disp.state_name(gid) == 'SUCCEEDED')
            for _ in range(2):
                async with http.post(cancel_url) as res:
                    assert (await res.json())['state'] == 'CANCELING'
            if mode in ('arrival', 'empty_cancel_list'):
                if mode == 'empty_cancel_list':
                    # Jazzy returns ERROR_NONE with an empty list on callback refusal.
                    until(lambda: bool(cancels))
                    server.release.set_result(None)
                until(lambda: gid in done and not d.outbox
                      and bridge.commands.get('run01')['state'] != 'CANCELING')
                expected = 'ARRIVED' if mode == 'arrival' else 'REVIEW'
                async with http.post(cancel_url) as res:
                    assert (await res.json())['state'] == expected
                assert d.sent_count == 1 and cancels == ([] if mode == 'arrival' else [gid])
                return
            until(lambda: server.action_handle.is_cancel_requested)
            assert launched == [child]
            assert not owner.send(gid, uuid4().hex, lambda: pytest.fail('late child'))
            assert cancels == [gid] and not done
            server.release.set_result(None)
            until(lambda: gid in done and d.disp.state_name(gid) == 'CANCELED' and not d.outbox)
            if mode != 'two_sources':
                assert bridge.commands.get('run01')['state'] == 'CANCELING'
            if mode != 'controller_busy':
                assert owner.finish(gid, child, GoalStatus.STATUS_CANCELED)
            until(lambda: bridge.commands.get('run01')['state'] != 'CANCELING')
            async with http.get(url + '/run01') as res:
                final = await res.json()
            assert final['state'] == ('CANCELED' if mode == 'stopped' else 'REVIEW')
            assert not bridge.commands.context()['ready']
            assert bridge.commands.claim_logistics('other', 'reserved') == 'owner_busy'
            async with http.post(url, json=dict(payload, command_id='run02')) as res:
                assert res.status == 409
            assert d.sent_count == 1 and cancels == [gid]

        async def trial():
            async with TestClient(TestServer(make_app(bridge.commands), host='127.0.0.1')) as http:
                await run(http)

        asyncio.run(trial())

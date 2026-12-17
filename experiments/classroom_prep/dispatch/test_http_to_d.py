"""Opt-in HTTP -> A SQLite -> D service -> fake Nav2 -> D reports -> HTTP.

No outside command or endpoint is accepted. All ROS entities share one process
and a random namespace, with automatic discovery OFF before rclpy.init().
"""
import asyncio
from contextlib import ExitStack, closing
from math import cos, sin
from time import monotonic
from uuid import uuid4

import pytest


@pytest.mark.parametrize('mode', ['succeed', 'reject', 'abort', 'result_error', 'inactive'])
def test_http_to_mock_action(isolated_mock, tmp_path, mode):
    import rclpy
    from amr_navigation.gate1_mock import DNavigationNode, MockNav2Server, uuid_hex
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    from experiments.classroom_prep.map.check_map import inspect_files
    from experiments.classroom_prep.map.prepare_pair import SIM
    from experiments.classroom_prep.map.reconcile import map_revision
    from logistics_msgs.srv import DispatchGoal, ReportGoalEvent
    from mission_manager.command_exchange import CommandExchange
    from mission_manager.navigation_commands import Conditions, NavigationCommands
    from mission_manager.navigation_http import make_app
    from aiohttp.test_utils import TestClient, TestServer

    if rclpy.ok():
        pytest.fail('run in a fresh process')
    path = SIM / 'waypoints.yaml'
    meta = SIM / 'maps/board_detour.yaml'
    files, points, *_ = inspect_files(meta, path)
    revision = map_revision(files['sha256'])
    executed, queued, events = [], [], []

    class Recorder(MockNav2Server):
        def execute(self, handle):
            pose = handle.request.pose
            executed.append((uuid_hex(handle.goal_id.uuid), pose.header.frame_id, pose.pose))
            return super().execute(handle)

    with ExitStack() as stack:
        action_mode = mode if mode in ('reject', 'abort') else 'succeed'
        state = 'inactive' if mode == 'inactive' else 'active'
        rclpy.init(args=['ad_mock', '--ros-args', '-r', '__ns:=/ad_' + uuid4().hex,
                          '-p', 'waypoints_file:=' + str(path), '-p', 'delay_sec:=0.1',
                          '-p', 'mode:=' + action_mode, '-p', 'lifecycle_state:=' + state,
                          '-p', 'fault_result_error:=' + str(mode == 'result_error').lower()])
        stack.callback(rclpy.try_shutdown)
        executor = SingleThreadedExecutor()

        def add(node):
            stack.callback(node.destroy_node)
            executor.add_node(node)
            stack.callback(executor.remove_node, node)
            return node

        add(Recorder())
        d = add(DNavigationNode())
        a = add(Node('a_http_rehearsal'))
        stack.callback(executor.shutdown)
        dispatch = a.create_client(DispatchGoal, 'dispatch_goal')
        exchange = None

        def on_report(msg, reply):
            events.append((msg.nav_goal_id, msg.event, msg.event_seq))
            reply.handled = exchange is not None and exchange.report(msg)
            return reply

        a.create_service(ReportGoalEvent, 'report_goal_event', on_report)

        def until(predicate):
            end = monotonic() + 8
            while not predicate():
                if monotonic() >= end:
                    if exchange is not None:
                        exchange.hold()
                    pytest.fail('MOCK deadline expired')
                executor.spin_once(timeout_sec=0.02)

        until(lambda: dispatch.service_is_ready() and d.report_cli.service_is_ready()
              and (d.disp.nav2_ready()[0] if state == 'active' else d.disp._lc_label == 'inactive'))
        current = 'HOME'

        def observe():
            return Conditions(stamp=monotonic(), map_revision=revision,
                              pose=d.waypoints[current], hardware=True, approved=True,
                              navigation=d.disp.nav2_ready()[0], stopped=not d.disp.has_pending(),
                              cancel_available=False)

        commands = stack.enter_context(closing(NavigationCommands(
            tmp_path / 'mock.db', sample=observe, dispatch=queued.append,
            request_cancel=lambda _: pytest.fail('D has no cancellation service'))))

        async def trial(http, target):
            nonlocal exchange, current
            prefix = '/v1/navigation'
            async with http.get(prefix + '/context') as res:
                before = await res.json()
            assert before['mode'] == 'MOCK' and before['map_revision'] == revision
            assert before['can_cancel'] is False
            body = dict(command_id='test-' + target, waypoint_id=target, map_revision=revision)
            url = prefix + '/commands'
            async with http.post(url, json=body) as res:
                ack = await res.json()
                if mode == 'inactive':
                    assert res.status == 409 and ack['reason'] == 'not_ready'
                    assert not queued and not executed and not d.sent_count
                    return
            assert ack['state'] == 'ACCEPTED'
            async with http.post(url, json=body) as res:
                assert await res.json() == ack
            assert len(queued) == 1
            ticket = queued.pop()
            assert ticket.goal_uuid == ack['goal_uuid']
            assert ticket.step_id == ('' if target == 'HOME' else body['command_id'])
            assert d.waypoints[target] == tuple(points[target][k] for k in ('x', 'y', 'yaw'))
            checked = inspect_files(meta, path)[0]
            exchange = CommandExchange(commands, ticket, map_revision(checked['sha256']))
            future = exchange.dispatch(dispatch.call_async)
            assert future is not None
            until(future.done)
            reply = future.result()
            exchange.receipt(reply)
            assert reply.result == DispatchGoal.Response.RESULT_ACCEPTED
            until(lambda: exchange.closed and not d.outbox)
            async with http.get(url + '/' + ticket.command_id) as res:
                final = await res.json()
            assert final['goal_uuid'] == ticket.goal_uuid
            observed = [(code, seq) for gid, code, seq in events if gid == ticket.goal_uuid]
            assert observed and all(a[1] < b[1] for a, b in zip(observed, observed[1:]))
            if mode != 'succeed':
                assert final['state'] == 'REVIEW'
                async with http.post(url, json=dict(body, command_id='blocked')) as res:
                    assert res.status == 409 and (await res.json())['reason'] == 'not_ready'
                assert not queued and d.sent_count == 1
                return
            assert [e[0] for e in observed] == [ReportGoalEvent.Request.EVENT_ACCEPTED,
                                               ReportGoalEvent.Request.EVENT_SUCCEEDED]
            assert final['state'] == 'ARRIVED'
            gid, frame, pose = executed[-1]
            assert (gid, frame) == (ticket.goal_uuid, 'map')
            x, y, yaw = d.waypoints[target]
            assert (pose.position.x, pose.position.y) == (x, y)
            orientation = (pose.orientation.z, pose.orientation.w)
            assert orientation == pytest.approx((sin(yaw / 2), cos(yaw / 2)))
            current = target

        async def rehearse():
            async with TestClient(TestServer(make_app(commands), host='127.0.0.1')) as http:
                await trial(http, 'S1')
                if mode == 'succeed':
                    assert d.sent_count == 1 and not queued
                    await trial(http, 'HOME')
                    assert d.sent_count == len(executed) == len({e[0] for e in executed}) == 2

        asyncio.run(rehearse())

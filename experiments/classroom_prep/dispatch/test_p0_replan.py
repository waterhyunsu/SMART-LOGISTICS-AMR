"""E HTTP → A's durable state → C's directed optimizer, with no D or device I/O."""
import asyncio
from concurrent.futures import Future
from itertools import permutations
import json
from pathlib import Path
from time import monotonic
from types import SimpleNamespace
from uuid import uuid4

import pytest


@pytest.mark.parametrize('late_reply', [False, True])
def test_web_replan_two_slots_and_separate_home(isolated_mock, tmp_path, monkeypatch, late_reply):
    httpx = pytest.importorskip('httpx', minversion='0.27')
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[3] / "web_control"))
    from aiohttp.test_utils import TestServer
    from app.http_mission import HttpMissionClient
    from app.mission_client import job_steps
    from logistics_msgs.srv import OptimizeRoute
    from mission_manager.navigation_boundary import NavigationDispatchBoundary
    from mission_manager.node import MissionManager, NavigationObservation
    from mission_manager.web_gateway import WebMission, make_app
    from rclpy.context import Context
    from rclpy.parameter import Parameter
    from route_optimizer.cost_snapshot import build_snapshot, load_snapshot
    from route_optimizer.node import optimize_route

    points = ['HOME', 'S1', 'S2', 'G1', 'G2']
    # Synthetic directed path lengths make the second pickup cheaper than
    # proceeding straight to the first dropoff. HOME is outside C's task order.
    short = set(zip(points, points[1:] + ['HOME']))
    paths = [dict(start=a, goal=b, succeeded=True, error_code=0,
                  poses=[(0, 0), (1 if (a, b) in short else 4, 0)])
             for a, b in permutations(points, 2)]
    metadata = dict(map='fixture', planner='fixture', global_costmap='fixture', waypoints=points)
    path = tmp_path / 'costs.json'
    path.write_text(json.dumps(build_snapshot(metadata, paths)))
    revision, stops, costs = load_snapshot(path)

    context = Context()
    context.init(args=[])
    node = MissionManager(context=context, namespace=f'/p0_{uuid4().hex}', parameter_overrides=[
        Parameter('database_path', value=str(tmp_path / 'mission.db')),
        Parameter('monitor_bag_slots', value=True), Parameter('max_payload_bags', value=2)])
    now = monotonic()
    monkeypatch.setattr('mission_manager.node.monotonic', lambda: now)
    sent = []
    boundary = NavigationDispatchBoundary(node)
    available = SimpleNamespace(service_is_ready=lambda: True)
    nav = SimpleNamespace(dispatch_client=available, lookup_client=available,
                          dispatch=lambda goal: boundary.submit_once(
                              boundary.prepare_dispatch(goal), sent.append))
    node.optimizer.service_is_ready = lambda: True
    web = WebMission(node, nav, revision, stops, costs=costs)

    def optimize():
        result = optimize_route(node.request, OptimizeRoute.Response(), costs=costs,
                                cost_revision=revision, waypoint_ids=stops, max_payload_bags=2)
        assert result.success and result.method == 'exhaustive'
        return result

    def receive(result):
        # Control only the delivery time, using the actual C response and A poller.
        node.future = Future()
        node.future.set_result(result)
        node._poll_optimizer()

    async def trial(client):
        nonlocal now
        mid = (await client.snapshot())['mission_id']
        node.observe_slots(False, False)
        await client.register_jobs(job_steps('A', 'S1', 'G1'), None, None, mid)
        receive(optimize())
        assert (await client.request_mission_run(mid))['outcome'] == 'accepted'
        web.advance()
        first, = sent
        assert first.goal.step_id == 'A-PICKUP'
        for _ in range(2):
            await client.register_jobs(job_steps('B', 'S2', 'G2'), None, None, mid)
        assert node.request.request_id == 2 and node.request.start_waypoint_id == 'S1'
        result = optimize()
        suffix = ['B-PICKUP', 'A-DROPOFF', 'B-DROPOFF']
        assert list(result.ordered_step_ids) == suffix and result.estimated_distance_m == 3.
        if late_reply:
            # Supersede a valid result with the same mission, base plan and costs.
            node.request_plan('S1', revision)
        receive(result)
        state = await client.snapshot()
        assert state['plan_status'] == ('rejected' if late_reply else 'deferred')
        assert state['order'] == ['A-DROPOFF'] and state['active_version'] == 1
        assert state['current_goal']['attempt_id'] == first.goal.attempt_id

        for index, (step, beams) in enumerate([
                ('A-PICKUP', (True, False)), ('B-PICKUP', (True, True)),
                ('A-DROPOFF', (False, True)), ('B-DROPOFF', (False, False))]):
            web.advance()
            assert len(sent) == index + 1 and sent[-1].goal.step_id == step
            assert boundary.observe(sent[-1], NavigationObservation.ARRIVED)
            assert await client.handoff('early-' + step, mid, step) == 'rejected'
            if step == 'A-DROPOFF':
                # Keep both bags aboard. E polls twice at each boundary, while
                # the injected A clock advances and no further goal may leave.
                ids = {}
                for tick in range(123):
                    now += 0.5
                    node.observe_slots(True, True)
                    web.advance()
                    if tick not in (0, 59, 60, 61, 119, 120, 122):
                        continue
                    left, right = await asyncio.gather(client.snapshot(), client.snapshot())
                    assert left == right and len(sent) == 3
                    if tick < 60:
                        assert 'unloading_alert' not in left
                        continue
                    alert = left['unloading_alert']
                    level = 'staff' if tick < 120 else 'control'
                    assert alert['level'] == level and alert['target_slot'] == 1
                    assert alert['step_id'] == step
                    assert ids.setdefault(level, alert['alert_id']) == alert['alert_id']
                assert len(set(ids.values())) == 2
            node.observe_slots(*beams)
            assert 'unloading_alert' not in await client.snapshot()
            web.advance()
            state = await client.snapshot()
            assert state['waiting_confirmation'] and state['bag_slots']['handoff_ready']
            assert state['active_version'] == (1 if index == 0 else 2)
            assert len(sent) == index + 1
            for _ in range(2):
                assert await client.handoff('ok-' + step, mid, step) == 'accepted'
            if index == 0:
                if late_reply:
                    web.advance()
                    assert sent == [first] and not web.authorized
                    assert (await client.request_mission_run(mid))['outcome'] == 'rejected'
                    assert node.request.start_waypoint_id == 'S1'
                    receive(optimize())
                    assert (await client.request_mission_run(mid))['outcome'] == 'accepted'
                state = await client.snapshot()
                assert state['active_version'] == 2 and state['order'] == suffix
                assert not node.state.apply(result)
                assert node.state.active_version == 2 and node.state.order == suffix

        assert (await client.snapshot())['mission_status'] == 'returning_home'
        web.advance()
        home = sent[-1]
        assert len(sent) == len({ticket.nav_goal_id for ticket in sent}) == 5
        assert home.goal.step_id is None and home.goal.waypoint_id == 'HOME'
        assert not boundary.observe(first, NavigationObservation.ARRIVED)
        assert boundary.observe(home, NavigationObservation.ARRIVED)
        assert (await client.snapshot())['mission_status'] == 'completed'

    async def run():
        async with TestServer(make_app(web), host='127.0.0.1') as server:
            client = HttpMissionClient(str(server.make_url('/')),
                                       transport=httpx.AsyncHTTPTransport(trust_env=False))
            try:
                await trial(client)
            finally:
                await client.stop()

    try:
        asyncio.run(run())
    finally:
        node.destroy_node()
        context.shutdown()

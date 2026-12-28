"""A's snapshot gate with C's in-process optimizer, no navigation services."""
from concurrent.futures import Future
from itertools import permutations
import json

import pytest

from logistics_msgs.srv import OptimizeRoute
from mission_manager.node import NavigationObservation
from mission_manager.web_gateway import WebMission
from route_optimizer.cost_snapshot import build_snapshot, load_snapshot
from route_optimizer.node import optimize_route
from test_recovery_integration import manager


@pytest.fixture
def snapshot(tmp_path):
    # G2 is reachable, but the recorded return direction has no path.
    points = ['HOME', 'S1', 'S2', 'G1', 'G2']
    short = [('HOME', 'S1'), ('S1', 'G1'), ('G1', 'S2'), ('S2', 'G2')]
    results = [
        dict(start=a, goal=b, succeeded=(a, b) != ('G2', 'HOME'), error_code=0,
             poses=[(0, 0), (1 if (a, b) in short else 4, 0)])
        for a, b in permutations(points, 2)]
    meta = dict(map='example', planner='sim', waypoints=points, global_costmap='sim')
    path = tmp_path / 'costs.json'
    path.write_text(json.dumps(build_snapshot(meta, results)))
    return load_snapshot(path)


def reply(node, snapshot):
    rev, points, costs = snapshot
    result = optimize_route(node.request, OptimizeRoute.Response(), costs=costs,
                            cost_revision=rev, waypoint_ids=points)
    assert result.success
    node.future = Future()
    node.future.set_result(result)
    node._poll_optimizer()
    return list(result.ordered_step_ids)


def test_replan_cannot_end_at_a_stop_with_no_return(tmp_path, snapshot):
    rev, points, costs = snapshot
    with manager(tmp_path / 'db') as node:
        web = WebMission(node, None, rev, points, costs=costs)
        mid = node.state.mission_id
        web.register(mid, 'A', 'S1', 'G1')
        reply(node, snapshot)
        goal = node.claim_next_goal()
        assert goal.step_id == 'A-PICKUP'
        web.register(mid, 'B', 'S2', 'G2')
        assert reply(node, snapshot) == ['A-DROPOFF', 'B-PICKUP', 'B-DROPOFF']
        assert node.plan_status == 'rejected' and node.candidate is None
        assert node.current_goal() == goal
        assert node.arrive(goal.step_id)
        assert web.handoff(mid, goal.step_id, 'load')['outcome'] == 'accepted'
        assert node.state.active_version == 1 and node.state.order == ['A-DROPOFF']
        assert node.state.completed == {'A-PICKUP'}


def test_same_stop_can_be_visited_en_route_to_reachable_home(tmp_path, snapshot):
    rev, points, costs = snapshot
    with manager(tmp_path / 'db') as node:
        web = WebMission(node, None, rev, points, costs=costs)
        mid = node.state.mission_id
        web.register(mid, 'A', 'S1', 'G1')
        reply(node, snapshot)
        goal = node.claim_next_goal()
        web.register(mid, 'B', 'G2', 'G1')
        candidate = reply(node, snapshot)
        assert node.plan_status == 'deferred' and node.state.active_version == 1
        assert node.arrive(goal.step_id)
        assert web.handoff(mid, goal.step_id, 'load')['outcome'] == 'accepted'
        assert node.state.active_version == 2 and node.state.order == candidate
        assert node.claim_next_goal().step_id == candidate[0]


@pytest.mark.parametrize('last', ['G1', 'HOME'])
def test_reachable_plan_keeps_home_separate_from_unloading(tmp_path, snapshot, last):
    rev, points, costs = snapshot
    with manager(tmp_path / 'db') as node:
        web = WebMission(node, None, rev, points, costs=costs)
        mid = node.state.mission_id
        web.register(mid, 'A', 'S1', last)
        reply(node, snapshot)
        for step in ('A-PICKUP', 'A-DROPOFF'):
            assert node.claim_next_goal().step_id == step
            assert node.arrive(step)
            assert node.mission_status != 'completed'
            assert web.handoff(mid, step, step)['outcome'] == 'accepted'
        goal = node.claim_next_goal()
        if last == 'HOME':
            assert goal is None and node.mission_status == 'completed'
        else:
            assert goal.waypoint_id == 'HOME' and goal.step_id is None


@pytest.mark.parametrize('phase', ['waiting', 'unloaded', 'returning'])
def test_legacy_plan_cannot_claim_unreachable_home_after_restart(tmp_path, snapshot, phase):
    rev, points, costs = snapshot
    db = tmp_path / 'legacy'
    with manager(db) as node:
        web = WebMission(node, None, rev, points)
        mid = node.state.mission_id
        web.register(mid, 'A', 'S1', 'G2')
        reply(node, snapshot)
        for step in ('A-PICKUP', 'A-DROPOFF'):
            assert node.claim_next_goal().step_id == step
            assert node.arrive(step)
            if step == 'A-DROPOFF' and phase == 'waiting':
                break
            assert web.handoff(mid, step, step)['outcome'] == 'accepted'
        if phase == 'returning':
            assert node.claim_next_goal().waypoint_id == 'HOME'
    with manager(db) as node:
        web = WebMission(node, None, rev, points, costs=costs)
        web.ready = lambda: True
        if phase == 'returning':
            check = node.begin_recovery_check()
            assert node.handle_recovery_observation(check, NavigationObservation.NO_ACTIVE_GOAL)
            assert node.approve_goal_retry(check) is None and node.state.recovery_required
            return
        if phase == 'waiting':
            check = node.begin_recovery_check()
            assert node.handle_recovery_observation(check, NavigationObservation.ARRIVED)
            # The operator can still acknowledge the already-arrived delivery.
            assert web.run(mid)['outcome'] == 'accepted'
            assert web.handoff(mid, 'A-DROPOFF', 'unload')['outcome'] == 'accepted'
            web.advance()
            assert not web.authorized
        assert web.run(mid)['outcome'] == 'rejected'
        assert not web.authorized and node.claim_next_goal() is None
        assert node.state.home_status == 'away'

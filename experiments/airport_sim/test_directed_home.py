"""Exercise the real snapshot callback and A's gates without spinning a node."""
from itertools import permutations
import json
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile

import pytest
from logistics_msgs.msg import TaskStep
from logistics_msgs.srv import OptimizeRoute
from mission_manager.contract import MissionState
from mission_manager.node import MissionManager
from route_optimizer.cost_snapshot import build_snapshot, load_snapshot
from route_optimizer.node import bind_service, optimize_route


def job(name, pickup, dropoff):
    return [
        TaskStep(job_id=name, step_id=name+'p', kind=TaskStep.PICKUP, waypoint_id=pickup),
        TaskStep(job_id=name, step_id=name+'d', kind=TaskStep.DROPOFF,
                 waypoint_id=dropoff, prerequisite_ids=[name+'p']),
    ]


def table(tmp_path, *blocked):
    points = ['HOME', 'S1', 'G1', 'S2', 'G2']
    short = {('HOME', 'S1'), ('S1', 'G1'), ('G1', 'S2'), ('S2', 'G2')}
    results = [
        dict(start=a, goal=b, succeeded=(a, b) not in blocked, error_code=0,
             poses=[(0, 0), (1 if (a, b) in short else 4, 0)])
        for a, b in permutations(points, 2)]
    path = tmp_path / 'costs.json'
    path.write_text(json.dumps(build_snapshot(
        dict(map='test', planner='sim', waypoints=points, global_costmap='sim'), results)))
    return path


def check(path, steps, *, limit=1, current=None, start='HOME', success=True):
    revision, callback = bind_service(path, limit)
    rev, _, costs = load_snapshot(path)
    state = MissionState('test', steps)
    state.current = current
    request = state.request(start, rev)
    reply = callback(request, OptimizeRoute.Response())
    assert reply.cost_revision == revision == rev
    assert reply.success == state.valid_candidate(reply) == success
    if success:
        order = list(reply.ordered_step_ids)
        gate = SimpleNamespace(state=state, max_payload_bags=limit)
        MissionManager.bind_cost_snapshot(gate, rev, costs)
        assert MissionManager._reachable(gate, order, rev, start=start)
        assert MissionManager._fits_capacity(gate, ([current] if current else []) + order)
        assert not MissionManager._reachable(gate, order, 'stale', start=start)
    else:
        assert not reply.ordered_step_ids and reply.failure_reason
    return reply


def test_alternative_instead_of_cheapest_dead_end(tmp_path):
    path = table(tmp_path, ('G2', 'HOME'))
    steps = job('A', 'S1', 'G1') + job('B', 'S2', 'G2')
    rev, points, costs = load_snapshot(path)
    state = MissionState('legacy', steps)
    old = optimize_route(state.request('HOME', rev), OptimizeRoute.Response(),
                         costs=costs, cost_revision=rev, waypoint_ids=points, max_payload_bags=1)
    gate = SimpleNamespace(state=state)
    MissionManager.bind_cost_snapshot(gate, rev, costs)
    assert old.success and old.estimated_distance_m == 4
    assert not MissionManager._reachable(gate, old.ordered_step_ids, rev, start='HOME')
    reply = check(path, steps)
    assert list(reply.ordered_step_ids) == ['Bp', 'Bd', 'Ap', 'Ad']
    assert reply.estimated_distance_m == 10  # separate G1 -> HOME adds 4 only at return


@pytest.mark.parametrize('limit', [1, 2])
def test_current_pickup_constrains_replan(tmp_path, limit):
    steps = job('A', 'S1', 'G1') + job('B', 'S2', 'G2')
    reply = check(table(tmp_path, ('G2', 'HOME')), steps, start='S1', current='Ap',
                  limit=limit, success=limit == 2)
    if limit == 1:
        assert 'HOME' in reply.failure_reason
    else:
        assert list(reply.ordered_step_ids) == ['Bp', 'Bd', 'Ad']


@pytest.mark.parametrize('blocked', [('HOME', 'S1'), ('S1', 'G1'), ('G1', 'HOME')])
def test_reverse_does_not_replace_missing_forward(tmp_path, blocked):
    result = check(table(tmp_path, blocked), job('A', 'S1', 'G1'), success=False)
    assert ('HOME' in result.failure_reason) == (blocked[1] == 'HOME')
    assert 'capacity' not in result.failure_reason


def test_dropoff_at_home_needs_no_extra_leg(tmp_path):
    reply = check(table(tmp_path, ('G2', 'HOME')), job('A', 'S1', 'HOME'))
    assert reply.estimated_distance_m == 5
    assert list(reply.ordered_step_ids) == ['Ap', 'Ad']


def test_archived_airport_snapshot(tmp_path):
    path = tmp_path / 'airport.json'
    with ZipFile(Path(__file__).parent / 'results/measurement_inputs.zip') as archive:
        path.write_bytes(archive.read('cost_snapshot.json'))
    reply = check(path, job('A', 'S1', 'G2') + job('B', 'S1', 'G1'))
    assert list(reply.ordered_step_ids) == ['Ap', 'Ad', 'Bp', 'Bd']
    assert reply.estimated_distance_m == pytest.approx(30.348520016897535)


@pytest.mark.parametrize('limit', [1, 2])
def test_all_subsets_of_six_directed_edges(tmp_path, limit):
    """Compare C against A's acceptance predicates on every task permutation."""
    edges = [('HOME', 'S1'), ('S1', 'G1'), ('G1', 'S2'), ('S2', 'G2'),
             ('G1', 'HOME'), ('G2', 'HOME')]
    for mask in range(1 << len(edges)):
        blocked = [edge for bit, edge in enumerate(edges) if mask & (1 << bit)]
        path = table(tmp_path, *blocked)
        rev, _, costs = load_snapshot(path)
        state = MissionState('test', job('A', 'S1', 'G1') + job('B', 'S2', 'G2'))
        gate = SimpleNamespace(state=state, max_payload_bags=limit)
        MissionManager.bind_cost_snapshot(gate, rev, costs)
        request = state.request('HOME', rev)
        _, callback = bind_service(path, limit)
        result = callback(request, OptimizeRoute.Response())
        distances = {}
        for order in permutations(state.steps):
            candidate = OptimizeRoute.Response(success=True, ordered_step_ids=list(order),
                                               request_id=request.request_id, cost_revision=rev,
                                               mission_id='test', base_version=0)
            if (state.valid_candidate(candidate) and MissionManager._fits_capacity(gate, order)
                    and MissionManager._reachable(gate, order, rev, start='HOME')):
                route = ['HOME', *(state.steps[k].waypoint_id for k in order)]
                distances[order] = sum(costs[a, b] for a, b in zip(route, route[1:]))
        assert result.success == bool(distances), blocked
        if distances:
            best = min(distances.values())
            assert distances[tuple(result.ordered_step_ids)] == result.estimated_distance_m == best
        else:
            assert result.failure_reason and not result.ordered_step_ids

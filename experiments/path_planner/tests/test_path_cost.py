"""MOCK tests of the rebuilt NavFn cost grid and the cost summed along recorded paths. No ROS."""

import json
import os

import pytest

import approach_core as ac
import bench_core as core
import path_cost
from test_approach import make_result, write_map


@pytest.mark.parametrize('distance, cost', [
    (0.0, 254), (0.22, 253), (0.5, 108), (0.70, 59), (0.71, 0),
])
def test_inflation_cost(distance, cost):
    assert path_cost.inflation_cost(distance, 0.22, 0.70, 3.0) == cost


def test_navfn_costs_and_path_cost(tmp_path):
    grid = ac.load_grid(write_map(tmp_path, ['######', '......', '......', '.....?']))
    costs = path_cost.navfn_costs(grid, 0.22, 0.70, 3.0)
    rows = [costs[j * grid.width:(j + 1) * grid.width] for j in range(grid.height)]
    assert rows[3] == [254] * 6                      # occupied
    assert rows[2] == [136] * 6                      # 0.5 m from the wall: 50 + 0.8 * 108
    assert rows[1] == [50] * 6                       # beyond the inflation radius
    assert rows[0] == [50] * 5 + [254]               # unknown is not planned through and not inflated
    assert path_cost.path_cost(grid, costs, [(0.25, 0.75), (2.25, 0.75)]) == pytest.approx(4 * 50)
    assert path_cost.path_cost(grid, costs, [(0.25, 1.25), (2.25, 1.25)]) == pytest.approx(4 * 136)
    assert path_cost.path_cost(grid, costs, [(0.25, 0.75)]) == 0.0


def test_rows_for_pair_lists_both_directions_per_planner(tmp_path):
    out, scenario = make_result(tmp_path)
    scenarios = core.load_scenarios(scenario)
    grid = ac.load_grid(scenarios.map_yaml)
    costs = path_cost.navfn_costs(grid, 0.22, 0.70, 3.0)
    with open(os.path.join(out, 'paths.json'), encoding='utf-8') as f:
        recorded = json.load(f)['paths']
    rows = path_cost.rows_for_pair(recorded, scenarios, grid, costs, 'p')
    assert sorted((r['planner_id'], r['from_to']) for r in rows) == sorted(
        (planner, run) for planner in {e['planner_id'] for e in recorded} for run in ('p:fwd', 'p:rev'))
    assert all(r['cost'] >= 50 * r['length_m'] / grid.resolution - 1e-6 for r in rows)
    assert path_cost.rows_for_pair(recorded, scenarios, grid, costs, 'q') == []      # no path was returned

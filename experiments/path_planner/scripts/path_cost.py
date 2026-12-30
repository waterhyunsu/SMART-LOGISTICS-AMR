#!/usr/bin/env python3
"""Costmap cost collected along the recorded paths of one pair, both directions. No ROS.

    python3 experiments/path_planner/scripts/path_cost.py <results/experiment_id> --pair HOME-S1 [--params f]

NavFn minimises cost, not length, and the cost of a cell does not depend on the driving direction. So when the
two directions of a pair take different sides of an obstacle, the reversed path of one direction is a valid
candidate for the other. This prints, per planner and direction, the planned length and the cost summed along
the path, which shows which of the two the cost prefers.

The cost grid is rebuilt here from the map file with the Nav2 formulas (static layer + inflation layer, then
NavFn's ``50 + 0.8 * cost``). It is not read from the running costmap, so it is a reconstruction: use it to
compare paths on the same grid, not as the planner's own potential.
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import approach_core as ac  # noqa: E402
import bench_core as core  # noqa: E402

BENCH_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_PARAMS = os.path.join(BENCH_DIR, 'config', 'navfn_compare_real_draft.yaml')
LETHAL, INSCRIBED, NO_INFORMATION = 254, 253, 255      # nav2_costmap_2d
COST_NEUTRAL, COST_FACTOR, COST_OBS = 50, 0.8, 254     # nav2_navfn_planner


def inflation_cost(distance, inscribed_radius, inflation_radius, scaling):
    """nav2_costmap_2d InflationLayer cost at ``distance`` m (cell centre to cell centre) from an occupied cell."""
    if distance == 0.0:
        return LETHAL
    if distance <= inscribed_radius:
        return INSCRIBED
    if distance > inflation_radius:
        return 0
    return int((INSCRIBED - 1) * math.exp(-scaling * (distance - inscribed_radius)))


def navfn_costs(grid, inscribed_radius, inflation_radius, scaling):
    """NavFn cost per cell (row 0 at the bottom): 50..253 where it may plan, 254 elsewhere (allow_unknown false)."""
    w, h, r = grid.width, grid.height, grid.resolution
    costmap = [LETHAL if s == ac.OCCUPIED else NO_INFORMATION if s == ac.UNKNOWN else 0 for s in grid.cells]
    reach = int(math.ceil(inflation_radius / r))
    kernel = [(di, dj, inflation_cost(math.hypot(di, dj) * r, inscribed_radius, inflation_radius, scaling))
              for dj in range(-reach, reach + 1) for di in range(-reach, reach + 1) if (di, dj) != (0, 0)]
    kernel = [k for k in kernel if k[2] > 0]
    for i, j in ac.obstacle_cells(grid):
        for di, dj, cost in kernel:
            x, y = i + di, j + dj
            if 0 <= x < w and 0 <= y < h and costmap[y * w + x] < cost:      # never lowers lethal or unknown
                costmap[y * w + x] = cost
    return [min(int(COST_NEUTRAL + COST_FACTOR * c), COST_OBS - 1) if c < INSCRIBED else COST_OBS for c in costmap]


def path_cost(grid, costs, points, step_cells=0.1):
    """Sum of cell cost x cells travelled along the path (free space: 50 per cell)."""
    total = 0.0
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        n = max(1, int(math.ceil(length / (grid.resolution * step_cells))))
        for k in range(n):
            t = (k + 0.5) / n
            i, j = grid.index(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            cell = costs[j * grid.width + i] if 0 <= i < grid.width and 0 <= j < grid.height else COST_OBS
            total += length / n / grid.resolution * cell
    return total


def costmap_params(params_file):
    ros = core._load_yaml(params_file)['global_costmap']['global_costmap']['ros__parameters']
    layer = ros['inflation_layer']
    return float(ros['robot_radius']), float(layer['inflation_radius']), float(layer['cost_scaling_factor'])


def rows_for_pair(recorded, scenarios, grid, costs, pair_id):
    """One row per planner and direction of the pair on the scenario map (most frequent recorded path)."""
    rows = []
    for run in scenarios.runs:
        if run.pair_id != pair_id or run.map_variant:
            continue
        for entry in recorded:
            start, goal = (run.start.x, run.start.y, run.start.yaw_deg), (run.goal.x, run.goal.y, run.goal.yaw_deg)
            paths = ac.find_paths([entry], '', entry['planner_id'], start, goal)
            if not paths:
                continue
            points = [tuple(p) for p in paths[0]['poses']]
            length, cost = core.path_length(points), path_cost(grid, costs, points)
            rows.append({'planner_id': entry['planner_id'], 'direction': run.direction,
                         'from_to': run.run_id, 'length_m': length, 'cost': cost,
                         'cost_per_cell': cost / (length / grid.resolution) if length else 0.0})
    return rows


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('results', help='result folder written by run_compare.py')
    p.add_argument('--pair', required=True, help='pair id of the scenario, e.g. HOME-S1')
    p.add_argument('--scenarios', default='', help='scenario yaml (default: the one named in meta.json)')
    p.add_argument('--params', default=DEFAULT_PARAMS, help='planner params with the global costmap values')
    args = p.parse_args(argv)
    with open(os.path.join(args.results, 'meta.json'), encoding='utf-8') as f:
        meta = json.load(f)
    with open(os.path.join(args.results, 'paths.json'), encoding='utf-8') as f:
        recorded = json.load(f)['paths']
    scenario_file = args.scenarios or os.path.join(BENCH_DIR, meta['scenario_file'])
    scenarios = core.load_scenarios(scenario_file)
    if core.scenario_version(scenario_file) != meta['scenario_version']:
        raise SystemExit('scenario changed since the run')
    radius, inflation, scaling = costmap_params(args.params)
    grid = ac.load_grid(scenarios.map_yaml)
    rows = rows_for_pair(recorded, scenarios, grid, navfn_costs(grid, radius, inflation, scaling), args.pair)
    if not rows:
        raise SystemExit(f'no recorded path for pair {args.pair}')
    print(f"# {meta['experiment_id']} · {args.pair} 경로 비용 (지도에서 다시 만든 비용 격자, "
          f"robot_radius {radius}, inflation {inflation}/{scaling})\n")
    print('| 설정 | 방향 | 계획 거리 (m) | 경로 비용 합 | 칸당 평균 비용 |\n| --- | --- | --- | --- | --- |')
    for r in sorted(rows, key=lambda r: (r['planner_id'], r['direction'])):
        print(f"| {r['planner_id']} | {r['from_to']} | {r['length_m']:.4f} | {r['cost']:.0f} | "
              f"{r['cost_per_cell']:.1f} |")
    return 0


if __name__ == '__main__':
    sys.exit(main())

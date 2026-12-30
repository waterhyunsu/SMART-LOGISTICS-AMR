#!/usr/bin/env python3
"""Stop-yaw proposal per waypoint from the planned paths of one planner.

Reads a finished run_compare.py result folder (meta.json, paths.json) and its scenario. No ROS.

    python3 experiments/path_planner/scripts/yaw_proposal.py <results/experiment_id> [--planner NavFnDijkstra]

For every directed run on the scenario map it takes the heading of the last ``--window`` m (arrival) and of the
first ``--window`` m (departure) of the planned path. Per waypoint it then proposes the yaw at the centre of the
smallest arc that holds all arrival headings: no other single yaw has a smaller worst-case turn after arriving.
Round trips from ``--hub`` list the turn at the far point with the scenario yaw, with the proposed yaw and the
least possible one (the angle between arriving and setting off again).

NavFn does not use the goal orientation, so the paths stay the same when only a yaw changes. Planned paths are
not driven paths, and a stop yaw also has to suit the handover side: the output is a proposal.
"""

import argparse
import csv
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import approach_core as ac  # noqa: E402
import bench_core as core  # noqa: E402

BENCH_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROUTE_FIELDS = ['experiment_id', 'planner_id', 'scenario_id', 'from', 'to', 'departure_heading_deg',
                'arrival_heading_deg', 'goal_yaw_deg', 'turn_at_goal_deg', 'proposed_yaw_deg',
                'turn_with_proposed_deg']
POINT_FIELDS = ['experiment_id', 'planner_id', 'point', 'x', 'y', 'yaw_deg', 'arrivals', 'max_turn_deg',
                'proposed_yaw_deg', 'max_turn_with_proposed_deg', 'arrival_headings_deg']
TRIP_FIELDS = ['experiment_id', 'planner_id', 'hub', 'point', 'arrival_heading_deg', 'departure_heading_deg',
               'least_turn_deg', 'turn_with_yaw_deg', 'turn_with_proposed_deg']


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('results', help='result folder written by run_compare.py')
    p.add_argument('--scenarios', default='', help='scenario yaml (default: the one named in meta.json)')
    p.add_argument('--planner', default='NavFnDijkstra', help='planner_id whose paths are used')
    p.add_argument('--hub', default='HOME', help='point the round trips start from')
    p.add_argument('--window', type=float, default=0.30, help='m of path used for a heading')
    p.add_argument('--out', default='', help='output folder (default: the result folder)')
    return p.parse_args(argv)


def point_names(scenarios):
    """{(x, y, yaw): name} and the ordered names of the scenario points."""
    doc = core._load_yaml(scenarios.path)
    poses = {name: core._pose(name, value) for name, value in doc['points'].items()}
    return {(p.x, p.y, p.yaw_deg): n for n, p in reversed(list(poses.items()))}, poses


def _abs_turn(a, b):
    return abs(ac.wrap_deg(a - b))


def build(recorded, scenarios, planner_id, window, hub, experiment_id=''):
    """(route rows, point rows, round-trip rows) for the runs on the scenario map that returned a path."""
    names, poses = point_names(scenarios)
    routes, seen = [], set()
    for run in scenarios.runs:
        start = (run.start.x, run.start.y, run.start.yaw_deg)
        goal = (run.goal.x, run.goal.y, run.goal.yaw_deg)
        if run.map_variant or (start, goal) in seen:     # the same request may appear in two pairs
            continue
        seen.add((start, goal))
        paths = ac.find_paths(recorded, '', planner_id, start, goal)
        if not paths:
            continue
        pts = paths[0]['poses']
        arrive, leave = ac.approach_heading(pts, window), ac.departure_heading(pts, window)
        if arrive is None:
            continue
        routes.append({'experiment_id': experiment_id, 'planner_id': planner_id, 'scenario_id': run.run_id,
                       'from': names[start], 'to': names[goal], 'departure_heading_deg': round(leave, 1),
                       'arrival_heading_deg': round(arrive, 1), 'goal_yaw_deg': run.goal.yaw_deg,
                       'turn_at_goal_deg': round(ac.wrap_deg(run.goal.yaw_deg - arrive), 1)})
    points, proposed = [], {}
    for name, pose in poses.items():
        arrivals = [r['arrival_heading_deg'] for r in routes if r['to'] == name]
        if not arrivals:
            continue
        centre, half = ac.enclosing_arc(arrivals)
        proposed[name] = round(centre, 1)
        points.append({'experiment_id': experiment_id, 'planner_id': planner_id, 'point': name, 'x': pose.x,
                       'y': pose.y, 'yaw_deg': pose.yaw_deg, 'arrivals': len(arrivals),
                       'max_turn_deg': round(max(_abs_turn(pose.yaw_deg, a) for a in arrivals), 1),
                       'proposed_yaw_deg': proposed[name], 'max_turn_with_proposed_deg': round(half, 1),
                       'arrival_headings_deg': ';'.join(str(a) for a in arrivals)})
    for r in routes:
        r['proposed_yaw_deg'] = proposed[r['to']]
        r['turn_with_proposed_deg'] = round(ac.wrap_deg(proposed[r['to']] - r['arrival_heading_deg']), 1)
    trips = []
    by = {(r['from'], r['to']): r for r in routes}
    for name, pose in poses.items():
        out, back = by.get((hub, name)), by.get((name, hub))
        if name == hub or not out or not back:
            continue
        arrive, leave = out['arrival_heading_deg'], back['departure_heading_deg']
        both = lambda yaw: round(_abs_turn(yaw, arrive) + _abs_turn(leave, yaw), 1)  # noqa: E731
        trips.append({'experiment_id': experiment_id, 'planner_id': planner_id, 'hub': hub, 'point': name,
                      'arrival_heading_deg': arrive, 'departure_heading_deg': leave,
                      'least_turn_deg': round(_abs_turn(leave, arrive), 1), 'turn_with_yaw_deg': both(pose.yaw_deg),
                      'turn_with_proposed_deg': both(proposed[name])})
    return routes, points, trips


def render_md(routes, points, trips, meta, planner_id, window, hub):
    lines = [
        f"# {meta['experiment_id']} · 정차 방향(yaw) 제안", '',
        f"- run_mode: **{meta['run_mode']}** ({meta.get('note') or '-'})",
        f"- config_version: `{meta['config_version']}` / map_version: `{meta['map_version']}`",
        f"- `{planner_id}`의 계획 경로에서 처음 {window} m(출발 방향)와 마지막 {window} m(도착 방향)의 직선 방향을 쓴다. "
        "각도는 +X가 0°, 반시계가 +다.",
        "- 제안 yaw는 그 지점으로 들어오는 모든 도착 방향을 담는 가장 작은 호의 가운데다. "
        "하나의 yaw로는 도착 후 돌 각도의 최댓값을 이보다 줄일 수 없다.",
        "- NavFn은 목표 방향을 쓰지 않으므로 yaw만 바꾸면 경로는 그대로다. 계획 경로의 값이고 주행 결과가 아니다. "
        "정차 방향은 인계 위치와도 맞아야 하므로 제안이다.", '',
        '## 지점별 제안', '',
        '| 지점 | 현재 yaw (°) | 들어오는 구간 수 | 도착 방향들 (°) | 현재 yaw에서 돌 각도 최대 (°) | 제안 yaw (°) '
        '| 제안 yaw에서 돌 각도 최대 (°) |',
        '| --- | --- | --- | --- | --- | --- | --- |']
    for p in points:
        lines.append(f"| {p['point']} | {p['yaw_deg']} | {p['arrivals']} | {p['arrival_headings_deg'].replace(';', ', ')} "
                     f"| {p['max_turn_deg']} | {p['proposed_yaw_deg']} | {p['max_turn_with_proposed_deg']} |")
    lines += ['', f'## {hub} 왕복', '',
              f'{hub}에서 가서 정차한 뒤 {hub}로 돌아올 때 그 지점에서 도는 각도의 합(도착 방향 → yaw → 출발 방향)이다. '
              '최소는 도착 방향과 출발 방향 사이의 각도로, yaw가 그 사이에 있으면 된다.', '',
              '| 지점 | 도착 방향 (°) | 돌아갈 때 출발 방향 (°) | 최소 (°) | 현재 yaw (°) | 제안 yaw (°) |',
              '| --- | --- | --- | --- | --- | --- |']
    for t in trips:
        lines.append(f"| {t['point']} | {t['arrival_heading_deg']} | {t['departure_heading_deg']} "
                     f"| {t['least_turn_deg']} | {t['turn_with_yaw_deg']} | {t['turn_with_proposed_deg']} |")
    lines += ['', '## 구간별', '',
              '| 구간 | 출발 방향 (°) | 도착 방향 (°) | 현재 yaw에서 돌 각도 (°) | 제안 yaw에서 돌 각도 (°) |',
              '| --- | --- | --- | --- | --- |']
    for r in routes:
        lines.append(f"| {r['from']} → {r['to']} | {r['departure_heading_deg']} | {r['arrival_heading_deg']} "
                     f"| {r['turn_at_goal_deg']} | {r['turn_with_proposed_deg']} |")
    return '\n'.join(lines) + '\n'


def _write_csv(path, fields, rows):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main(argv=None):
    args = parse_args(argv)
    with open(os.path.join(args.results, 'meta.json'), encoding='utf-8') as f:
        meta = json.load(f)
    paths_file = os.path.join(args.results, 'paths.json')
    if not os.path.exists(paths_file):
        raise SystemExit(f'{paths_file} not found: the run was made before paths were recorded')
    with open(paths_file, encoding='utf-8') as f:
        recorded = json.load(f)['paths']
    scenario_file = args.scenarios or os.path.join(BENCH_DIR, meta['scenario_file'])
    scenarios = core.load_scenarios(scenario_file)
    version = core.scenario_version(scenario_file)
    if version != meta['scenario_version']:
        raise SystemExit(f"scenario changed since the run: {version} != {meta['scenario_version']}")
    routes, points, trips = build(recorded, scenarios, args.planner, args.window, args.hub, meta['experiment_id'])
    if not routes:
        raise SystemExit(f'no recorded path of {args.planner!r} on the scenario map')
    out = args.out or args.results
    os.makedirs(out, exist_ok=True)
    _write_csv(os.path.join(out, 'yaw_routes.csv'), ROUTE_FIELDS, routes)
    _write_csv(os.path.join(out, 'yaw_proposal.csv'), POINT_FIELDS, points)
    _write_csv(os.path.join(out, 'yaw_round_trips.csv'), TRIP_FIELDS, trips)
    text = render_md(routes, points, trips, meta, args.planner, args.window, args.hub)
    with open(os.path.join(out, 'yaw_proposal.md'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    print(text)
    print(f'written: {out}')


if __name__ == '__main__':
    main()

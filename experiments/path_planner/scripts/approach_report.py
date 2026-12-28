#!/usr/bin/env python3
"""Table for the approach review: success rate, planned distance, planning time, smallest clearance and the
heading of the last stretch of each planned path, per directed pair and planner.

Reads a finished run_compare.py result folder (trials.csv, meta.json, paths.json) and the scenario map. No ROS.

    python3 experiments/path_planner/scripts/approach_report.py <results/experiment_id> [--out <dir>] [--svg]

The clearance is the distance from the path points (robot centre) to the nearest occupied cell of the static map
file. ``body_margin`` subtracts ``--robot-radius``. The approach heading is the direction of the straight line over
the last ``--window`` m of the path; ``turn_at_goal`` is the goal yaw minus that heading (the rotation left to do
at the goal). Planned paths are not driven paths.
"""

import argparse
import csv
import json
import math
import os
import statistics
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import approach_core as ac  # noqa: E402
import bench_core as core  # noqa: E402

BENCH_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIELDS = [
    'experiment_id', 'scenario_id', 'map_variant', 'planner_id', 'algorithm', 'trials', 'plan_successes',
    'success_rate', 'planned_distance_mean', 'planning_time_median', 'distinct_paths', 'min_clearance',
    'body_margin', 'min_clearance_x', 'min_clearance_y', 'approach_heading_deg', 'goal_yaw_deg',
    'turn_at_goal_deg', 'failure_reasons', 'mid_clearance', 'mid_body_margin', 'mid_clearance_x',
    'mid_clearance_y']
GOAL_FIELDS = ['point', 'x', 'y', 'yaw_deg', 'front', 'left', 'back', 'right']


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('results', help='result folder written by run_compare.py')
    p.add_argument('--scenarios', default='', help='scenario yaml (default: the one named in meta.json)')
    p.add_argument('--out', default='', help='output folder (default: the result folder)')
    p.add_argument('--robot-radius', type=float, default=0.22, help='m, subtracted for body_margin')
    p.add_argument('--window', type=float, default=0.30, help='m of path used for the approach heading')
    p.add_argument('--end-skip', type=float, default=0.50,
                   help='m of path left out at both ends for mid_clearance')
    p.add_argument('--svg', action='store_true', help='also draw one paths_<scenario>.svg per directed pair')
    return p.parse_args(argv)


def read_trials(path):
    with open(path, newline='', encoding='utf-8') as f:
        return [r for r in csv.DictReader(f) if r['warmup'] != 'True']


def _num(rows, key):
    return [float(r[key]) for r in rows if r[key] != '']


def _r(value, digits):
    return '' if value is None else round(value, digits)


def build_rows(trials, recorded, scenarios, grids, radius, window, end_skip):
    """One row per (scenario run, planner), in first-seen order."""
    runs = {r.run_id: r for r in scenarios.runs}
    cells = {v: ac.obstacle_cells(g) for v, g in grids.items()}
    groups = {}
    for t in trials:
        groups.setdefault((t['scenario_id'], t['planner_id']), []).append(t)
    rows = []
    for (scenario_id, planner_id), ts in groups.items():
        run = runs[scenario_id]
        ok = [t for t in ts if t['plan_success'] == 'True']
        dist, ptime = _num(ok, 'planned_distance'), _num(ts, 'planning_time')
        start = (run.start.x, run.start.y, run.start.yaw_deg)
        goal = (run.goal.x, run.goal.y, run.goal.yaw_deg)
        paths = ac.find_paths(recorded, run.map_variant, planner_id, start, goal)
        grid = grids[run.map_variant]
        worst, where, mid, mid_at = None, None, None, None
        for p in paths:
            d, at = ac.path_clearance(grid, cells[run.map_variant], p['poses'])
            if d is not None and (worst is None or d < worst):
                worst, where = d, at
            d, at = ac.path_clearance(grid, cells[run.map_variant], p['poses'], end_skip)
            if d is not None and (mid is None or d < mid):
                mid, mid_at = d, at
        heading = ac.approach_heading(paths[0]['poses'], window) if paths else None
        rows.append({
            'experiment_id': ts[0]['experiment_id'], 'scenario_id': scenario_id, 'map_variant': run.map_variant,
            'planner_id': planner_id, 'algorithm': ts[0]['algorithm'], 'trials': len(ts), 'plan_successes': len(ok),
            'success_rate': round(100.0 * len(ok) / len(ts), 1),
            'planned_distance_mean': _r(statistics.fmean(dist), 4) if dist else '',
            'planning_time_median': _r(statistics.median(ptime), 3) if ptime else '',
            'distinct_paths': len(paths), 'min_clearance': _r(worst, 3),
            'body_margin': _r(worst - radius, 3) if worst is not None else '',
            'min_clearance_x': _r(where[0], 2) if where else '', 'min_clearance_y': _r(where[1], 2) if where else '',
            'approach_heading_deg': _r(heading, 1), 'goal_yaw_deg': run.goal.yaw_deg,
            'turn_at_goal_deg': _r(ac.wrap_deg(run.goal.yaw_deg - heading), 1) if heading is not None else '',
            'failure_reasons': ';'.join(sorted({t['failure_reason'] for t in ts if t['failure_reason']})),
            'mid_clearance': _r(mid, 3), 'mid_body_margin': _r(mid - radius, 3) if mid is not None else '',
            'mid_clearance_x': _r(mid_at[0], 2) if mid_at else '',
            'mid_clearance_y': _r(mid_at[1], 2) if mid_at else ''})
    return rows


def goal_rows(scenarios, grid, radius):
    """Free distance around every distinct pose of the scenario, minus the robot radius (scenario map only)."""
    seen, rows = {}, []
    doc = core._load_yaml(scenarios.path)
    for name, value in doc['points'].items():
        pose = core._pose(name, value)
        if (pose.x, pose.y, pose.yaw_deg) in seen:
            continue
        seen[(pose.x, pose.y, pose.yaw_deg)] = name
        if grid.state_at(pose.x, pose.y) != ac.FREE:
            continue                                  # failure-case points outside the free area
        sides = ac.goal_sides(grid, pose)
        rows.append({'point': name, 'x': pose.x, 'y': pose.y, 'yaw_deg': pose.yaw_deg,
                     **{k: round(v - radius, 2) for k, v in sides.items()}})
    return rows


def _cell(value):
    return '-' if value == '' else str(value)


def render_md(rows, goals, meta, radius, window, end_skip):
    lines = [
        f"# {meta['experiment_id']} · 접근 방향과 여유", '',
        f"- run_mode: **{meta['run_mode']}** ({meta.get('note') or '-'})",
        f"- config_version: `{meta['config_version']}` / map_version: `{meta['map_version']}`",
        f"- 최소 여유는 계획 경로 점(로봇 중심)에서 정적 지도의 가장 가까운 점유 칸까지의 거리(m)다. "
        f"차체 여유는 여기서 로봇 반경 {radius} m를 뺀 값이다.",
        f"- 구간 중간 여유는 경로 양 끝 {end_skip} m를 뺀 나머지에서 잰 값이다. 출발·도착 지점 자체가 벽에 가까우면 "
        "전체 최소 여유가 그 지점에서 나오므로 따로 적는다. 경로가 짧아 남는 점이 없으면 비운다.",
        f"- 접근 방향은 경로 마지막 {window} m 구간의 직선 방향(도, +X가 0, 반시계가 +)이다. "
        "목표에서 돌 각도 = 목표 yaw − 접근 방향.",
        '- 계획 경로 기준이며 주행 결과가 아니다. 위치 추정 오차, 실제 차체 외곽, 주행 중 센서 장애물은 반영하지 않는다.',
        '',
        '| 실행 | 플래너 | 성공 | 계획 거리 평균 (m) | 계획 시간 중앙값 (ms) | 서로 다른 경로 수 | 최소 여유 (m) | 차체 여유 (m) '
        '| 구간 중간 최소 여유 (m) | 구간 중간 차체 여유 (m) | 그 위치 (x, y) | 접근 방향 (°) | 목표 yaw (°) '
        '| 목표에서 돌 각도 (°) | 실패 사유 |',
        '| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    for r in rows:
        where = f"({r['mid_clearance_x']}, {r['mid_clearance_y']})" if r['mid_clearance_x'] != '' else '-'
        lines.append(
            f"| {r['scenario_id']} | {r['planner_id']} ({r['algorithm']}) | {r['plan_successes']}/{r['trials']} "
            f"| {_cell(r['planned_distance_mean'])} | {_cell(r['planning_time_median'])} | {r['distinct_paths']} "
            f"| {_cell(r['min_clearance'])} | {_cell(r['body_margin'])} | {_cell(r['mid_clearance'])} "
            f"| {_cell(r['mid_body_margin'])} | {where} "
            f"| {_cell(r['approach_heading_deg'])} | {r['goal_yaw_deg']} | {_cell(r['turn_at_goal_deg'])} "
            f"| {r['failure_reasons'] or '-'} |")
    lines += ['', '## 지점 주변 여유', '',
              f'지점 중심에서 정차 방향 기준 앞·왼쪽·뒤·오른쪽으로 비어 있지 않은 첫 칸(점유·미확인·지도 밖)까지의 거리에서 '
              f'로봇 반경 {radius} m를 뺀 값(m)이다. 차단 사본이 아닌 시나리오 지도 기준이다.', '',
              '| 지점 | x | y | yaw (°) | 앞 | 왼쪽 | 뒤 | 오른쪽 |', '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for g in goals:
        lines.append(f"| {g['point']} | {g['x']} | {g['y']} | {g['yaw_deg']} | {g['front']} | {g['left']} "
                     f"| {g['back']} | {g['right']} |")
    return '\n'.join(lines) + '\n'


COLORS = {'astar': '#d9480f', 'dijkstra': '#1864ab'}


def render_svg(grid, run, entries, scale=120.0):
    """Map, the recorded paths of both planners, start (circle) and goal (arrow) for one directed pair."""
    w, h, r = grid.width * grid.resolution * scale, grid.height * grid.resolution * scale, grid.resolution * scale

    def px(x, y):
        return (x - grid.origin[0]) * scale, h - (y - grid.origin[1]) * scale

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.0f}" height="{h + 24:.0f}" '
           f'viewBox="0 0 {w:.0f} {h + 24:.0f}">', f'<rect width="{w:.0f}" height="{h + 24:.0f}" fill="#fff"/>']
    for j in range(grid.height):
        i = 0
        while i < grid.width:  # one rect per run of equal cells in a row keeps the file small
            state, first = grid.state(i, j), i
            while i < grid.width and grid.state(i, j) == state:
                i += 1
            if state != ac.FREE:
                fill = '#343a40' if state == ac.OCCUPIED else '#dee2e6'
                out.append(f'<rect x="{first * r:.1f}" y="{h - (j + 1) * r:.1f}" width="{(i - first) * r:.1f}" '
                           f'height="{r:.1f}" fill="{fill}"/>')
    for algorithm, planner_id, paths in entries:
        for p in paths:
            pts = ' '.join(f'{a:.1f},{b:.1f}' for a, b in (px(x, y) for x, y in p['poses']))
            out.append(f'<polyline points="{pts}" fill="none" stroke="{COLORS.get(algorithm, "#333")}" '
                       f'stroke-width="2" stroke-opacity="0.85"/>')
    sx, sy = px(run.start.x, run.start.y)
    gx, gy = px(run.goal.x, run.goal.y)
    ax = gx + 22 * math.cos(math.radians(run.goal.yaw_deg))
    ay = gy - 22 * math.sin(math.radians(run.goal.yaw_deg))
    out += [f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="5" fill="#2b8a3e"/>',
            f'<circle cx="{gx:.1f}" cy="{gy:.1f}" r="5" fill="#c92a2a"/>',
            f'<line x1="{gx:.1f}" y1="{gy:.1f}" x2="{ax:.1f}" y2="{ay:.1f}" stroke="#c92a2a" stroke-width="2"/>']
    legend = ' / '.join(f'{pid} ({alg})' for alg, pid, _ in entries)
    out += [f'<text x="4" y="{h + 16:.0f}" font-family="sans-serif" font-size="12" fill="#212529">'
            f'{run.run_id} · green start, red goal and yaw · orange A*, blue Dijkstra · {legend}</text>', '</svg>']
    return '\n'.join(out) + '\n'


def main(argv=None):
    args = parse_args(argv)
    with open(os.path.join(args.results, 'meta.json'), encoding='utf-8') as f:
        meta = json.load(f)
    paths_file = os.path.join(args.results, 'paths.json')
    if not os.path.exists(paths_file):
        raise SystemExit(f'{paths_file} not found: the run was made before paths were recorded')
    with open(paths_file, encoding='utf-8') as f:
        recorded = json.load(f)['paths']
    scenario_file = args.scenarios or os.path.normpath(os.path.join(BENCH_DIR, meta['scenario_file']))
    scenarios = core.load_scenarios(scenario_file)
    if core.scenario_version(scenarios.path) != meta['scenario_version'] \
            or core.map_version(scenarios.map_name, scenarios.map_yaml) != meta['map_version']:
        raise SystemExit('the scenario or map file differs from the one the result was measured on')
    trials = read_trials(os.path.join(args.results, 'trials.csv'))
    out_dir = args.out or args.results
    os.makedirs(out_dir, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='approach_maps_') as work:
        grids = {v: ac.load_grid(path) for v, path in ac.variant_maps(scenarios, work).items()}
    rows = build_rows(trials, recorded, scenarios, grids, args.robot_radius, args.window, args.end_skip)
    goals = goal_rows(scenarios, grids[''], args.robot_radius)
    core._write_csv(os.path.join(out_dir, 'approach.csv'), FIELDS, rows)
    core._write_csv(os.path.join(out_dir, 'goal_sides.csv'), GOAL_FIELDS, goals)
    with open(os.path.join(out_dir, 'approach.md'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(render_md(rows, goals, meta, args.robot_radius, args.window, args.end_skip))
    if args.svg:
        planners = {p['planner_id']: p['algorithm'] for p in meta['planners']}
        for run in scenarios.runs:
            start = (run.start.x, run.start.y, run.start.yaw_deg)
            goal = (run.goal.x, run.goal.y, run.goal.yaw_deg)
            entries = [(alg, pid, ac.find_paths(recorded, run.map_variant, pid, start, goal))
                       for pid, alg in planners.items()]
            if any(paths for _, _, paths in entries):
                name = 'paths_' + run.run_id.replace(':', '_') + '.svg'
                with open(os.path.join(out_dir, name), 'w', encoding='utf-8', newline='\n') as f:
                    f.write(render_svg(grids[run.map_variant], run, entries))
    print(render_md(rows, goals, meta, args.robot_radius, args.window, args.end_skip))
    print(f'written: {out_dir}')


if __name__ == '__main__':
    main()

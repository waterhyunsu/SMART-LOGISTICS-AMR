"""MOCK tests of the approach review: map classification, clearance, approach heading, goal sides, the recorded
paths and the report rows. No ROS."""

import csv
import json
import math
import os

import pytest

import approach_core as ac
import approach_report as report
import bench_core as core

BENCH_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REAL_DRAFT = os.path.join(BENCH_DIR, 'config', 'navfn_compare_real_draft.yaml')
BASE = os.path.join(BENCH_DIR, 'config', 'navfn_compare.yaml')
SIM_SCENARIOS = [os.path.join(BENCH_DIR, 'scenarios', f'classroom_sim_{m}.yaml')
                 for m in ('r2_reference', 'board_detour', 'board_wait')]


def write_map(tmp_path, rows, resolution=0.5, origin=(0.0, 0.0)):
    """rows: strings from the top image row down; '#' occupied, '.' free, '?' unknown."""
    shade = {'#': 0, '.': 254, '?': 205}
    data = bytes(shade[c] for row in rows for c in row)
    (tmp_path / 'm.pgm').write_bytes(f'P5\n{len(rows[0])} {len(rows)}\n255\n'.encode('ascii') + data)
    (tmp_path / 'm.yaml').write_text(
        f'image: m.pgm\nmode: trinary\nresolution: {resolution}\norigin: [{origin[0]}, {origin[1]}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n', encoding='utf-8')
    return str(tmp_path / 'm.yaml')


@pytest.fixture
def room(tmp_path):
    # 6 x 4 cells of 0.5 m: a wall along the top, one unknown cell bottom right, free elsewhere.
    return ac.load_grid(write_map(tmp_path, ['######', '......', '......', '.....?']))


def test_grid_rows_start_at_the_bottom(room):
    assert (room.width, room.height) == (6, 4)
    assert room.state(0, 3) == ac.OCCUPIED and room.state(0, 0) == ac.FREE
    assert room.state(5, 0) == ac.UNKNOWN
    assert room.state(-1, 0) == ac.UNKNOWN and room.state(0, 4) == ac.UNKNOWN
    assert room.state_at(0.25, 1.75) == ac.OCCUPIED and room.state_at(2.9, 0.1) == ac.UNKNOWN


def test_non_trinary_map_is_refused(tmp_path):
    path = write_map(tmp_path, ['..', '..'])
    text = open(path, encoding='utf-8').read().replace('mode: trinary', 'mode: scale')
    open(path, 'w', encoding='utf-8').write(text)
    with pytest.raises(ValueError):
        ac.load_grid(path)


def test_clearance_is_measured_to_the_cell_edge(room):
    cells = ac.obstacle_cells(room)
    assert len(cells) == 6
    assert ac.clearance(room, cells, 1.0, 1.0) == pytest.approx(0.5)     # the wall starts at y = 1.5
    assert ac.clearance(room, cells, 1.0, 1.6) == 0.0                     # inside an occupied cell
    assert ac.clearance(room, [], 1.0, 1.0) is None


def test_path_clearance_reports_the_closest_point(room):
    cells = ac.obstacle_cells(room)
    best, where = ac.path_clearance(room, cells, [(0.5, 0.25), (1.0, 1.0), (1.5, 1.25), (2.0, 0.5)])
    assert best == pytest.approx(0.25) and where == (1.5, 1.25)
    assert ac.path_clearance(room, cells, []) == (None, None)


def test_mid_clearance_leaves_out_both_ends(room):
    cells = ac.obstacle_cells(room)
    # starts right under the wall, then runs along the bottom
    path = [(0.5, 1.4), (0.5, 0.9), (0.5, 0.4), (1.5, 0.4), (2.0, 0.4)]
    assert ac.path_clearance(room, cells, path)[0] == pytest.approx(0.1)
    best, where = ac.path_clearance(room, cells, path, 0.5)
    assert best == pytest.approx(0.6) and where == (0.5, 0.9)
    assert ac.middle(path, 0.0) == path
    assert ac.middle(path, 0.5) == [(0.5, 0.9), (0.5, 0.4), (1.5, 0.4)]
    assert ac.path_clearance(room, cells, [(0.5, 1.0), (0.8, 1.0)], 0.5) == (None, None)   # nothing left


def test_approach_heading_uses_the_last_stretch():
    # east for 2 m, then north for 0.4 m: the last 0.30 m points north
    path = [(0, 0), (1, 0), (2, 0), (2, 0.2), (2, 0.4)]
    assert ac.approach_heading(path, 0.30) == pytest.approx(90.0)
    # a window longer than the last leg mixes both legs
    assert 0.0 < ac.approach_heading(path, 1.0) < 90.0
    # shorter than the window: first point to last point
    assert ac.approach_heading([(0, 0), (-0.1, 0)], 0.30) == pytest.approx(180.0)
    assert ac.approach_heading([(1, 1)], 0.30) is None
    assert ac.approach_heading([(1, 1), (1, 1)], 0.30) is None


@pytest.mark.parametrize('angle,expected', [(0, 0), (190, -170), (-190, 170), (180, 180), (-180, 180), (540, 180)])
def test_wrap_deg(angle, expected):
    assert ac.wrap_deg(angle) == pytest.approx(expected)


def test_goal_sides_stop_at_occupied_unknown_and_map_edge(room):
    sides = ac.goal_sides(room, core.Pose2D(1.25, 0.75, 0.0))
    step = room.resolution / 10
    assert sides['left'] == pytest.approx(0.75, abs=step)      # wall at y = 1.5
    assert sides['right'] == pytest.approx(0.75, abs=step)     # map edge at y = 0
    assert sides['back'] == pytest.approx(1.25, abs=step)      # map edge at x = 0
    assert sides['front'] == pytest.approx(1.75, abs=step)     # map edge at x = 3 (row 1 is free up to there)
    turned = ac.goal_sides(room, core.Pose2D(1.25, 0.75, 90.0))
    assert turned['front'] == pytest.approx(sides['left'], abs=step)
    assert turned['right'] == pytest.approx(sides['front'], abs=step)
    low = ac.goal_sides(room, core.Pose2D(1.25, 0.25, 0.0))
    assert low['front'] == pytest.approx(1.25, abs=step)       # unknown cell from x = 2.5


def test_recorder_keeps_distinct_paths_per_request():
    a, b = core.Pose2D(0, 0, 0), core.Pose2D(1, 0, 0)
    answers = iter([
        core.PlanOutcome(True, [(0, 0), (1, 0)]), core.PlanOutcome(True, [(0, 0), (1, 0)]),
        core.PlanOutcome(True, [(0, 0), (0.5, 0.1), (1, 0)]), core.PlanOutcome(False, failure_reason='NO_VALID_PATH'),
        core.PlanOutcome(True, [(0, 0), ('x', 0)])])
    variant = ['']
    rec = ac.PathRecorder(lambda *_: next(answers), lambda: variant[0])
    for _ in range(5):
        rec('P', a, b)
    stored = rec.as_list()
    assert len(stored) == 1 and stored[0]['map_variant'] == '' and stored[0]['planner_id'] == 'P'
    assert [p['count'] for p in ac.find_paths(stored, '', 'P', (0, 0, 0), (1, 0, 0))] == [2, 1]
    assert ac.find_paths(stored, 'blocked', 'P', (0, 0, 0), (1, 0, 0)) == []
    assert ac.find_paths(stored, '', 'P', (1, 0, 0), (0, 0, 0)) == []


def test_recorder_returns_the_outcome_unchanged():
    out = core.PlanOutcome(True, [(0.123456, 0), (1, 0)], planning_time_ms=1.5)
    rec = ac.PathRecorder(lambda *_: out)
    assert rec('P', core.Pose2D(0, 0, 0), core.Pose2D(1, 0, 0)) is out
    assert out.poses == [(0.123456, 0), (1, 0)]
    assert rec.as_list()[0]['paths'][0]['poses'] == [[0.1235, 0.0], [1.0, 0.0]]


def test_real_draft_config_differs_from_the_base_only_in_the_reviewed_values():
    draft, base = core.load_planner_configs(REAL_DRAFT), core.load_planner_configs(BASE)
    core.check_comparison_pair(draft)
    assert [c.planner_id for c in draft] == [c.planner_id for c in base]
    for c in draft:
        assert c.params['tolerance'] == 0.0 and c.params['allow_unknown'] is False
    costmap = core._load_yaml(REAL_DRAFT)['global_costmap']['global_costmap']['ros__parameters']
    assert costmap['robot_radius'] == 0.22 and costmap['plugins'] == ['static_layer', 'inflation_layer']
    assert costmap['inflation_layer']['inflation_radius'] == 0.70


@pytest.mark.parametrize('path', SIM_SCENARIOS)
def test_classroom_sim_scenarios_have_twenty_directed_runs_on_free_cells(path):
    scenarios = core.load_scenarios(path)
    assert len(scenarios.runs) == 20 and len({r.run_id for r in scenarios.runs}) == 20
    assert all(r.expect == 'success' and not r.map_variant for r in scenarios.runs)
    grid = ac.load_grid(scenarios.map_yaml)
    for run in scenarios.runs:
        assert grid.state_at(run.start.x, run.start.y) == ac.FREE
        assert grid.state_at(run.goal.x, run.goal.y) == ac.FREE


def test_classroom_sim_points_match_the_public_waypoint_file():
    source = core._load_yaml(os.path.join(
        BENCH_DIR, '..', 'classroom_sim', '2026-12-14', 'planning', 'waypoints.yaml'))['waypoints']
    for path in SIM_SCENARIOS:
        points = core._load_yaml(path)['points']
        assert set(points) == set(source)
        for name, (x, y, yaw_deg) in points.items():
            assert (x, y) == (source[name]['x'], source[name]['y'])
            assert yaw_deg == pytest.approx(math.degrees(source[name]['yaw']))


def fake_planner(detour):
    """Straight line for Dijkstra; A* adds a corner at ``detour`` when given."""
    def plan(planner_id, start, goal):
        poses = [(start.x, start.y), (goal.x, goal.y)]
        if planner_id == 'NavFnAStar' and detour:
            poses.insert(1, detour)
        if goal.x > 2.4:
            return core.PlanOutcome(False, planning_time_ms=0.2, error_code=208, error_name='NO_VALID_PATH',
                                    failure_reason='NO_VALID_PATH')
        return core.PlanOutcome(True, poses, planning_time_ms=1.0 if planner_id == 'NavFnAStar' else 2.0)
    return plan


def make_result(tmp_path, detour=(1.25, 1.25)):
    map_yaml = write_map(tmp_path, ['######', '......', '......', '.....?'])
    scenario = tmp_path / 's.yaml'
    scenario.write_text(
        'scenario_set: t\nmap: {name: m, yaml: m.yaml}\n'
        'points: {a: [0.25, 0.75, 0], b: [2.25, 0.75, 90], far: [2.75, 0.25, 0]}\n'
        'pairs:\n  - {id: p, from: a, to: b, reverse: true, expect: success}\n'
        '  - {id: q, from: a, to: far, expect: failure}\n', encoding='utf-8')
    scenarios = core.load_scenarios(str(scenario))
    planners = core.load_planner_configs(BASE)
    recorder = ac.PathRecorder(fake_planner(detour))
    versions = {'config_version': core.config_version(BASE),
                'map_version': core.map_version(scenarios.map_name, map_yaml),
                'scenario_version': core.scenario_version(scenarios.path)}
    rows = core.run_trials(scenarios, planners, recorder, repeat=3, warmup=1, run_mode='MOCK',
                           experiment_id='exp', **versions)
    meta = {'experiment_id': 'exp', 'run_mode': 'MOCK', 'note': 'fake planner', **versions, 'repeat': 3,
            'warmup': 1, 'env': {}, 'scenario_file': 'unused',
            'planners': [{'planner_id': c.planner_id, 'algorithm': c.algorithm} for c in planners]}
    out = core.write_results(str(tmp_path / 'exp'), rows, core.summarize(rows), meta)
    with open(os.path.join(out, 'paths.json'), 'w', encoding='utf-8') as f:
        json.dump({'experiment_id': 'exp', 'paths': recorder.as_list()}, f)
    return out, str(scenario)


def read_rows(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def test_report_rows(tmp_path):
    out, scenario = make_result(tmp_path)
    report.main([out, '--scenarios', scenario, '--robot-radius', '0.2', '--end-skip', '0.5', '--svg'])
    rows = {(r['scenario_id'], r['planner_id']): r for r in read_rows(os.path.join(out, 'approach.csv'))}
    assert len(rows) == 6

    straight = rows[('p:fwd', 'NavFnDijkstra')]
    assert (straight['trials'], straight['plan_successes'], straight['success_rate']) == ('3', '3', '100.0')
    assert float(straight['planned_distance_mean']) == pytest.approx(2.0)
    assert float(straight['planning_time_median']) == pytest.approx(2.0)
    assert straight['distinct_paths'] == '1'
    assert float(straight['min_clearance']) == pytest.approx(0.75)
    assert float(straight['body_margin']) == pytest.approx(0.55)
    assert float(straight['approach_heading_deg']) == pytest.approx(0.0)
    assert float(straight['turn_at_goal_deg']) == pytest.approx(90.0)       # goal yaw 90, arrives heading east

    corner = rows[('p:fwd', 'NavFnAStar')]
    assert float(corner['min_clearance']) == pytest.approx(0.25)            # the corner point is 0.25 m from the wall
    assert (float(corner['min_clearance_x']), float(corner['min_clearance_y'])) == (1.25, 1.25)
    assert float(corner['planned_distance_mean']) > float(straight['planned_distance_mean'])
    assert (float(corner['mid_clearance']), float(corner['mid_body_margin'])) == (0.25, pytest.approx(0.05))
    assert straight['mid_clearance'] == straight['mid_clearance_x'] == ''   # two points, both are ends
    assert float(corner['approach_heading_deg']) < 0.0                      # comes down from the corner

    back = rows[('p:rev', 'NavFnDijkstra')]
    assert float(back['approach_heading_deg']) == pytest.approx(180.0)
    assert float(back['turn_at_goal_deg']) == pytest.approx(180.0)          # goal yaw 0, arrives heading west

    failed = rows[('q:fwd', 'NavFnDijkstra')]
    assert (failed['plan_successes'], failed['success_rate'], failed['failure_reasons']) == ('0', '0.0', 'NO_VALID_PATH')
    assert failed['planned_distance_mean'] == failed['min_clearance'] == failed['approach_heading_deg'] == ''
    assert failed['distinct_paths'] == '0'

    goals = {g['point']: g for g in read_rows(os.path.join(out, 'goal_sides.csv'))}
    assert set(goals) == {'a', 'b'}                                         # 'far' lies in the unknown cell
    assert float(goals['a']['left']) == pytest.approx(0.55, abs=0.03)
    assert float(goals['b']['front']) == pytest.approx(0.55, abs=0.03)      # b faces the wall

    text = open(os.path.join(out, 'approach.md'), encoding='utf-8').read()
    assert '| p:fwd | NavFnAStar (astar) | 3/3 |' in text and '## 지점 주변 여유' in text
    svgs = sorted(n for n in os.listdir(out) if n.endswith('.svg'))
    assert svgs == ['paths_p_fwd.svg', 'paths_p_rev.svg']                   # no figure for the failed run
    assert open(os.path.join(out, svgs[0]), encoding='utf-8').read().count('<polyline') == 2


def test_report_refuses_a_changed_map(tmp_path):
    out, scenario = make_result(tmp_path)
    write_map(tmp_path, ['######', '..#...', '......', '.....?'])
    with pytest.raises(SystemExit):
        report.main([out, '--scenarios', scenario])


def test_report_needs_recorded_paths(tmp_path):
    out, scenario = make_result(tmp_path)
    os.remove(os.path.join(out, 'paths.json'))
    with pytest.raises(SystemExit):
        report.main([out, '--scenarios', scenario])

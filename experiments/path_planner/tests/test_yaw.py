"""MOCK tests of the stop-yaw proposal, the box scenarios on the public classroom SIM maps and the
re-verification wrapper. No ROS."""

import csv
import os
import subprocess

import pytest

import approach_core as ac
import bench_core as core
import yaw_proposal
from test_approach import BENCH_DIR, make_result

BOX_SCENARIOS = {m: os.path.join(BENCH_DIR, 'scenarios', f'classroom_sim_{m}_box.yaml')
                 for m in ('r2_reference', 'board_detour', 'board_wait')}


@pytest.mark.parametrize('headings, centre, half', [
    ([30.0], 30.0, 0.0),
    ([10.0, 350.0], 0.0, 10.0),              # across 0
    ([169.0, 169.0], 169.0, 0.0),            # the same heading twice
    ([169.0, 169.0, 171.0], 170.0, 1.0),
    ([170.0, -170.0, 100.0], 145.0, 45.0),   # across 180
    ([-90.0, 90.0, 0.0], 0.0, 90.0),
])
def test_enclosing_arc(headings, centre, half):
    got = ac.enclosing_arc(headings)
    assert got == (pytest.approx(centre), pytest.approx(half))
    assert max(abs(ac.wrap_deg(got[0] - h)) for h in headings) == pytest.approx(half)


def test_enclosing_arc_without_headings():
    assert ac.enclosing_arc([]) == (None, None)


def test_departure_heading_uses_the_first_stretch():
    path = [(0.0, 0.0), (0.0, 0.2), (0.0, 0.4), (1.0, 0.4)]
    assert ac.departure_heading(path, window=0.3) == pytest.approx(90.0)
    assert ac.approach_heading(path, window=0.3) == pytest.approx(0.0)
    assert ac.departure_heading([(0.0, 0.0)]) is None


def read_rows(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def test_yaw_proposal_tables(tmp_path):
    out, scenario = make_result(tmp_path)        # a (yaw 0) <-> b (yaw 90), straight line along +X for Dijkstra
    yaw_proposal.main([out, '--scenarios', scenario, '--hub', 'a'])
    routes = {r['scenario_id']: r for r in read_rows(os.path.join(out, 'yaw_routes.csv'))}
    assert set(routes) == {'p:fwd', 'p:rev'}                                  # the failed run has no path
    assert (routes['p:fwd']['from'], routes['p:fwd']['to']) == ('a', 'b')
    assert float(routes['p:fwd']['arrival_heading_deg']) == pytest.approx(0.0)
    assert float(routes['p:fwd']['turn_at_goal_deg']) == pytest.approx(90.0)
    assert float(routes['p:fwd']['turn_with_proposed_deg']) == pytest.approx(0.0)
    assert float(routes['p:rev']['departure_heading_deg']) == pytest.approx(180.0)

    points = {p['point']: p for p in read_rows(os.path.join(out, 'yaw_proposal.csv'))}
    assert set(points) == {'a', 'b'}
    assert (float(points['b']['max_turn_deg']), float(points['b']['proposed_yaw_deg'])) == (90.0, 0.0)
    assert (float(points['a']['max_turn_deg']), float(points['a']['proposed_yaw_deg'])) == (180.0, 180.0)
    assert float(points['a']['max_turn_with_proposed_deg']) == 0.0

    trip, = read_rows(os.path.join(out, 'yaw_round_trips.csv'))             # a -> b -> a turns around at b
    assert trip['point'] == 'b'
    assert float(trip['least_turn_deg']) == pytest.approx(180.0)
    assert float(trip['turn_with_yaw_deg']) == pytest.approx(180.0)           # yaw 90 lies between 0 and 180
    assert float(trip['turn_with_proposed_deg']) == pytest.approx(180.0)
    text = open(os.path.join(out, 'yaw_proposal.md'), encoding='utf-8').read()
    assert '## a 왕복' in text and '| a → b | 0.0 | 0.0 | 90.0 | 0.0 |' in text


def test_yaw_proposal_uses_the_chosen_planner(tmp_path):
    out, scenario = make_result(tmp_path)        # A* comes down from the corner at (1.25, 1.25)
    yaw_proposal.main([out, '--scenarios', scenario, '--planner', 'NavFnAStar', '--hub', 'a'])
    routes = {r['scenario_id']: r for r in read_rows(os.path.join(out, 'yaw_routes.csv'))}
    assert float(routes['p:fwd']['arrival_heading_deg']) < 0.0
    with pytest.raises(SystemExit, match='no recorded path'):
        yaw_proposal.main([out, '--scenarios', scenario, '--planner', 'Missing'])


def test_yaw_proposal_refuses_a_changed_scenario(tmp_path):
    out, scenario = make_result(tmp_path)
    with open(scenario, 'a', encoding='utf-8') as f:
        f.write('# edited\n')
    with pytest.raises(SystemExit, match='scenario changed'):
        yaw_proposal.main([out, '--scenarios', scenario])


@pytest.mark.parametrize('name, blocked', [('r2_reference', {'success': 6}), ('board_detour', {'success': 4}),
                                           ('board_wait', {'success': 2, 'failure': 4})])
def test_box_scenarios(name, blocked):
    scenarios = core.load_scenarios(BOX_SCENARIOS[name])
    plain = [r for r in scenarios.runs if not r.map_variant]
    boxed = [r for r in scenarios.runs if r.map_variant]
    assert len(plain) == len(boxed) and all(r.expect == 'success' for r in plain)
    assert {e: sum(r.expect == e for r in boxed) for e in {r.expect for r in boxed}} == blocked
    base = core._load_yaml(os.path.join(BENCH_DIR, 'scenarios', f'classroom_sim_{name}.yaml'))
    assert core._load_yaml(BOX_SCENARIOS[name])['points'] == base['points']
    grid = ac.load_grid(scenarios.map_yaml)
    for run in boxed:
        for box in run.obstacles:                 # every box stands on free floor, 0.40 m square
            assert (box.size_x, box.size_y) == (0.4, 0.4)
            assert grid.state_at(box.cx, box.cy) == ac.FREE


def test_reverify_refuses_an_output_folder_inside_the_repository(tmp_path):
    script = os.path.join(BENCH_DIR, 'scripts', 'reverify.sh')
    inside = os.path.join(BENCH_DIR, 'results', 'should_not_be_created')
    done = subprocess.run(['bash', script, BOX_SCENARIOS['board_wait'], inside], capture_output=True, text=True)
    try:
        assert done.returncode == 2 and 'inside the repository' in done.stderr
    finally:
        if os.path.isdir(inside):
            os.rmdir(inside)

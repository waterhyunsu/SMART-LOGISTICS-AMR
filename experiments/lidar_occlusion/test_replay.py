import json
import subprocess
import sys

import pytest

from . import replay


def test_replay_separates_selection_and_observation():
    data = replay.load()
    assert len(data) == 13
    report = replay.run(data)
    assert report['motion_authorized'] is False
    for scene in ('leg', 'wall'):
        for posts, delta in [(1, 4), (4, -4)]:
            case = report[f'{posts}_{scene}']
            assert case['initial'] == 'unknown'
            assert case['turn_deg'] == delta
            assert case['final'] == ('obstacle' if scene == 'leg' else 'observed')
            assert case['nearest_m'] == pytest.approx(.985 if scene == 'leg' else 2., abs=.001)
    assert report['four_fixed_plus4'] == 'unknown'
    assert report['4_leg']['shadows_deg'] == [[-3.8, 2.3], [0., 3.5]]


def test_no_matching_view_no_inferred_result():
    data = replay.load()
    del data['four_posts_minus4_leg']
    result = replay.run(data)['4_leg']
    assert result['turn_deg'] == -4
    assert result['final'] == 'unknown'
    assert result['nearest_m'] is None


def test_cli_is_sim_only_and_results_reproduce():
    output = subprocess.check_output([sys.executable, '-m', 'experiments.lidar_occlusion.replay'])
    assert json.loads(output) == replay.run(replay.load())


def test_reference_views_do_not_request_turns():
    samples = replay.load()
    for name, expected in [('reference_leg', 'obstacle'), ('reference_wall', 'observed')]:
        case = replay.trial(samples[name], 0, [])
        assert case['initial'] == case['final'] == expected
        assert case['turn_deg'] is None


def test_nonzero_initial_yaw_uses_initial_forward_sector():
    samples = replay.load()
    assert replay.trial(samples['shifted_leg'], 1, [])['initial'] == 'unknown'


def test_short_turn_leaves_an_unobserved_edge_despite_visible_centre():
    report = replay.run(replay.load())
    assert report['four_minus3_wall'] == 'unknown'


def test_missing_one_post_followup_does_not_synthesize_visibility():
    samples = replay.load()
    del samples['shifted_wall']
    assert replay.run(samples)['1_wall']['final'] == 'unknown'

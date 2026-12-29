"""Stationary archive and direct leg planning. No publisher, graph or hardware."""
import json
import math

import pytest

from . import near_trip
from .stationary_amcl import convergence, raster


@pytest.fixture
def archive(tmp_path):
    pytest.importorskip('amr_navigation.near_goal')
    path = tmp_path/'map.yaml'
    path.write_text('image: m.pgm\nresolution: 0.05\norigin: [-2., -2., 0]\n'
                    'negate: 0\nfree_thresh: 0.196\noccupied_thresh: 0.65\n')
    (tmp_path/'m.pgm').write_bytes(b'P5\n80 80\n255\n'+bytes([254])*6400)
    seed = [0., 0., math.pi-.001]
    record = dict(seed=seed, poses=[dict(stamp_ns=t, pose=[0., 0., -math.pi+.001],
                                         variance=[.001, .0025, .001]) for t in range(1, 7)],
                  hashes=raster(path)[0], diagnostics=dict(time_ready=True),
                  motion_authorized=False)
    return path, record


def test_wrap_and_only_last_five(archive):
    path, record = archive
    record['poses'][0]['variance'][0] = .9
    result = near_trip.review(path, record, .22, 1.6)
    assert result['amcl']['heading_max_rad'] == pytest.approx(.002)
    assert result['issues'] == []
    assert result['source'] == 'ARCHIVE' and result['motion_authorized'] is False
    output = json.dumps(result)
    assert not any(k in output for k in ('stamp_ns', 'hashes', 'poses', 'HOME_START'))
    options = result['alternatives']
    assert not options['same_heading']['back']['within_nominal_limits']
    for leg in options['face_home'].values():
        assert leg['turn_rad'] == pytest.approx(math.pi)
        assert leg['within_nominal_limits'] and leg['imu_margin_s'] > 31


@pytest.mark.parametrize('delta,reason', [
    (dict(pose=[.021, 0., math.pi]), 'seed_position'),
    (dict(pose=[0., 0., math.pi-.032]), 'seed_heading'),
    (dict(variance=[.001, .00251, 0.]), 'xy_variance'),
])
def test_worst_of_five_and_timing_are_independent(archive, delta, reason):
    path, record = archive
    record['poses'][1].update(delta)
    record['diagnostics']['time_ready'] = False
    record['source'] = 'OFFLINE_REPLAY'
    result = near_trip.review(path, record, .22)
    assert result['source'] == 'OFFLINE_REPLAY'
    assert result['issues'] == [reason, 'timing']
    assert not result['motion_authorized']


@pytest.mark.parametrize('delta', [dict(stamp_ns=2), dict(variance=[-.01, 0., 0.]),
                                   dict(variance=[True, .01, 0.]), dict(pose=[0., 0., math.nan])])
def test_fail_closed_on_invalid_window(archive, delta):
    _, record = archive
    record['poses'][2].update(delta)
    with pytest.raises(ValueError):
        convergence(record['seed'], record['poses'])
    with pytest.raises(ValueError):
        convergence(record['seed'], record['poses'][:4])


@pytest.mark.parametrize('yaw', [0., 1., -1., math.pi, -math.pi, math.pi/2])
def test_split_preserves_endpoints_and_final_heading(yaw):
    start = 0., 0., yaw
    goal = .75*math.cos(yaw), .75*math.sin(yaw), yaw
    face_home = near_trip.turn_at_target(goal)
    assert face_home[:2] == goal[:2]
    for a, b in ((start, face_home), (face_home, start)):
        assert near_trip.budget(a, b, 0.)['turn_rad'] == pytest.approx(math.pi)
        assert not near_trip.budget(a, b, 33.)['within_nominal_limits']
    assert near_trip.budget(goal, start, 0.)['turn_rad'] == pytest.approx(math.tau)


def test_map_changed_or_unknown_corridor(archive):
    path, record = archive
    image = path.with_name('m.pgm')
    pixels = bytearray(image.read_bytes())
    pixels[-6400+40*80+32] = 205
    image.write_bytes(pixels)
    with pytest.raises(ValueError):
        near_trip.review(path, record, .22)
    record['hashes'] = raster(path)[0]
    assert near_trip.review(path, record, .22)['issues'] == ['static_corridor']

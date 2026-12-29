"""Synthetic trinary maps and measured-hit fixtures. No device or ROS imports."""
import json
import math

import numpy as np
import pytest

from .scan_seed import candidates, evaluate


@pytest.fixture
def room(tmp_path):
    def build(symmetric=False):
        cells = np.full((125, 149), 205, dtype=np.uint8)
        cells[10:115, 12:137] = 0
        cells[11:114, 13:136] = 254
        if not symmetric:
            cells[27:60, 24:40] = 0
            cells[98:114, 81:103] = 0
            cells[43:68, 122:136] = 0
        (tmp_path/'room.pgm').write_bytes(b'P5\n149 125\n255\n' + cells[::-1].tobytes())
        meta = tmp_path/'room.yaml'
        meta.write_text('image: room.pgm\nresolution: 0.05\norigin: [-3., -3., 0]\n'
                        'negate: 0\nfree_thresh: 0.196\noccupied_thresh: 0.65\n')
        x, y, yaw = .11, .54, 1.123
        step = math.tau/360
        angles = np.arange(360)*step + yaw
        r = np.arange(.15, 7., .005)
        u = ((x + 3 - .064*math.cos(yaw) + r*np.cos(angles[:, None]))/.05).astype(int)
        v = ((y + 3 - .064*math.sin(yaw) + r*np.sin(angles[:, None]))/.05).astype(int)
        hit = cells[v.clip(0,124),u.clip(0,148)] == 0
        distances = r[hit.argmax(axis=1)].tolist()
        return meta, (x,y,yaw), dict(angle_min=0., angle_increment=step, range_min=.16,
                                     range_max=7., ranges=distances)
    return build


def test_global_search_and_held_out(room):
    path, pose, scan = room()
    train = dict(scan, ranges=scan['ranges'][:-5])
    train['ranges'][15:31] = [None, 0., .3, .17, float('nan'), float('inf'), .07, 7.] * 2
    result = candidates(path, [train, train])
    candidate = result[0]
    assert math.dist(pose[:2], (candidate['x'],candidate['y'])) < .10
    assert abs(candidate['yaw'] - pose[2]) < .05
    assert candidate['rays'] == 339 and candidate['inlier_fraction'] > .90
    assert not candidate['motion_authorized']
    held = evaluate(path, [scan], pose)
    assert held['score'] > .85 and held['rays'] == 360
    assert held['score'] > evaluate(path, [scan], (0.,1.,-1.))['score']
    assert held['score'] > evaluate(path, [scan], pose, (0.,0.))['score']
    assert evaluate(path, [scan], (4.,2.,0.))['score'] == 0.
    json.dumps(result, allow_nan=False)


def test_symmetric_room_keeps_competing_poses(room):
    path, _, scan = room(symmetric=True)
    one, two, *_ = candidates(path, [scan])
    assert one['score'] - two['score'] < .02
    assert abs(abs(one['yaw'] - two['yaw']) - math.pi) < .05


def test_missing_rays_not_synthesized(room):
    path, pose, scan = room()
    scan['ranges'] = [.17, .3, 0., None, float('inf'), 7.]*60
    with pytest.raises(ValueError):
        candidates(path, [scan])
    with pytest.raises(ValueError):
        evaluate(path, [scan], pose)

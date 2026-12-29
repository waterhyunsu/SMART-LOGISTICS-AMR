import math

import pytest

from amr_navigation.near_goal import Grid, plan


def room(tmp_path, box=None):
    w, h, res, ox, oy = 80, 60, 0.05, -2.0, -1.5
    img = bytearray([205] * (w * h))
    for r in range(h):
        for c in range(w):
            x, y = ox + (c + .5) * res, oy + (r + .5) * res
            v = 205
            if -1.8 < x < 1.8 and -1.3 < y < 1.3:
                v = 254
            if box and box[0] < x < box[1] and box[2] < y < box[3]:
                v = 0
            img[(h - 1 - r) * w + c] = v
    (tmp_path / 'm.pgm').write_bytes(b'P5\n%d %d\n255\n' % (w, h) + bytes(img))
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nmode: trinary\nresolution: 0.05\n'
                                     'origin: [-2.0, -1.5, 0]\nnegate: 0\n'
                                     'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return Grid(tmp_path / 'm.yaml')


def test_forward_goal_in_open_room(tmp_path):
    poses, report = plan(room(tmp_path), -0.4, 0.0, 0.0)
    assert not report['problems']
    assert poses['F75']['x'] == pytest.approx(0.35) and poses['F75']['y'] == pytest.approx(0.0)
    assert poses['F75']['yaw'] == poses['HOME_START']['yaw'] == 0.0
    assert report['rotation_total_rad'] == pytest.approx(2 * math.pi, abs=1e-3)


def test_obstacle_or_edge_refused(tmp_path):
    _, report = plan(room(tmp_path, box=(0.0, 0.2, -0.1, 0.1)), -0.4, 0.0, 0.0)
    assert any('corridor' in p for p in report['problems'])
    _, report = plan(room(tmp_path), 1.0, 0.0, 0.0)
    assert any('goal' in p for p in report['problems'])


def test_distance_limits(tmp_path):
    g = room(tmp_path)
    for d in (0.16, 0.95):
        with pytest.raises(ValueError):
            plan(g, 0.0, 0.0, 0.0, distance=d)

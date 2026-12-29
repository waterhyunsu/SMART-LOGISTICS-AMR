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


@pytest.mark.parametrize("limits", [{"radius": -0.2}, {"radius": math.nan},
                                    {"margin": -1}, {"margin": math.nan}])
def test_invalid_clearance_arguments_refused(tmp_path, limits):
    with pytest.raises(ValueError):
        plan(room(tmp_path), -0.4, 0.0, 0.0, **limits)


@pytest.mark.parametrize("pgm", [b'', b'P5\n# no size', b'P5\n2 2\n255', b'P5\n0 1\n255\n'])
def test_incomplete_pgm_header_refused(tmp_path, pgm):
    from amr_navigation.near_goal import read_pgm
    path = tmp_path / 'invalid.pgm'
    path.write_bytes(pgm)
    with pytest.raises(ValueError):
        read_pgm(path)


def test_diagonal_corridor_corner_between_half_cell_samples(tmp_path):
    grid = room(tmp_path, box=(0., .05, 0., .05))
    # At 0.3625 m along the segment the top left corner is just inside 0.22 + 0.10 m.
    x = -(.3199 + .3625) / math.sqrt(2)
    y = .05 + (.3199 - .3625) / math.sqrt(2)
    _, report = plan(grid, x, y, math.pi / 4)
    assert report['corridor_margin_m'] == pytest.approx(.0999)
    assert any('corridor' in p for p in report['problems'])
    assert grid.corridor((-.1, .01), (.2, .01)) == 0
    assert grid.corridor((.2, .1), (-.1, .1)) == pytest.approx(.05)


def test_private_output_exclusive_and_outside_checkout(tmp_path):
    from amr_navigation.near_goal import main
    room(tmp_path)
    args = [str(tmp_path / 'm.yaml'), '--x', '0', '--y', '0', '--yaw', '0', '--out']
    repo = tmp_path / 'checkout'
    repo.mkdir()
    (repo / '.git').touch()
    alias = tmp_path / 'alias'
    alias.symlink_to(repo, target_is_directory=True)
    with pytest.raises(SystemExit, match='inside the repository'):
        main(args + [str(alias / 'poses.yaml')])
    assert not (repo / 'poses.yaml').exists()
    private = tmp_path / 'private.yaml'
    assert main(args + [str(private)]) == 0
    assert private.stat().st_mode & 0o777 == 0o600
    with pytest.raises(FileExistsError):
        main(args + [str(private)])

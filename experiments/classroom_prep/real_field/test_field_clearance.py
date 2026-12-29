"""Synthetic registered grids, independent of the classroom files."""
from dataclasses import replace
import json
import math
from types import SimpleNamespace

import pytest

from experiments.classroom_prep.map import check_map, draft_points, prepare_pair, reconcile
from .budget_bench import LegMonitor, PlanSample, ROUTE
from .field_clearance import GridSnapshot, SweptClearance
from .field_clearance_sim import audit
from .test_destinations import packet


def snapshot(revision):
    return GridSnapshot(revision, 'map', 10., 24, 22, .05, (-.1, -.1, 0.),
                        (0,) * (24*22), 'raw_occupancy')


def obstacle(grid, col, row, value):
    data = list(grid.data)
    data[row*grid.width+col] = value
    return replace(grid, data=tuple(data))


@pytest.fixture
def source(tmp_path):
    return packet(tmp_path/'source')


@pytest.fixture
def scene(source):
    now = [10.]
    sweep = SweptClearance(*source, radius_m=.05, clock=lambda: now[0])
    return sweep, snapshot(source[1]), now


@pytest.mark.parametrize('radius', [None, False, 0., -.1, math.nan, math.inf])
def test_radius_must_be_explicit(source, radius):
    with pytest.raises(ValueError):
        SweptClearance(*source, radius_m=radius, clock=lambda: 10.)


def test_reconcile_at_load_and_digest_the_open_raster(source, monkeypatch):
    files, revision = source
    with pytest.raises(ValueError):
        SweptClearance(files, 'other', radius_m=.05, clock=lambda: 10.)
    original = type(files).load

    def swapped(self, rev):
        stops = original(self, rev)
        self.map_yaml.write_bytes(self.map_yaml.read_bytes() + b'\n')
        return stops

    monkeypatch.setattr(type(files), 'load', swapped)
    with pytest.raises(ValueError, match='changed after reconciliation'):
        SweptClearance(*source, radius_m=.05, clock=lambda: 10.)


@pytest.mark.parametrize('pixel', [0, 150])
def test_static_unknown_and_obstacle_survive_dynamic_clear(source, pixel):
    files, _ = source
    # ROS row 4, PGM row 17. A full dynamic grid of zeros cannot clear it.
    image = files.map_yaml.with_suffix('.pgm')
    data = bytearray(image.read_bytes())
    data[-5*24+10] = pixel
    image.write_bytes(data)
    evidence = check_map.check(files.map_yaml, files.waypoints)
    files.d_report.write_text(json.dumps(evidence))
    pair = files.pair.with_name('new-pair')
    prepare_pair.prepare(files.map_yaml, files.waypoints, pair, sim_example=False)
    revision = reconcile.map_revision(evidence['sha256'])
    sweep = SweptClearance(replace(files, pair=pair), revision, radius_m=.05, clock=lambda: 10.)
    assert sweep.update(snapshot(revision))
    assert not sweep((0., .05), (.85, .05))
    assert sweep((0., .7), (.85, .7))


@pytest.mark.parametrize('occupancy', [100, 1, -1])
def test_new_obstacle_anywhere_along_sparse_segment_blocks_leg(scene, occupancy):
    sweep, grid, now = scene
    leg = LegMonitor(sweep)
    start, end = (0., .1), (.85, .1)
    ticket = SimpleNamespace(goal_uuid='a'*32, map_revision=grid.revision)
    plan = PlanSample(ticket.goal_uuid, 'b'*32, grid.revision, 10., (start, end), 0., 0., 0.)
    assert not sweep(start, end)
    assert sweep.update(grid) and leg.check(plan, ticket, start, end, now[0])
    now[0] = 10.05
    assert sweep.update(replace(obstacle(grid, 10, 4, occupancy), stamp=now[0]))
    assert sweep(start, start) and sweep(end, end)
    assert not sweep(end, start)
    assert not leg.check(replace(plan, stamp=now[0]), ticket, start, end, now[0])


def test_rounded_corners_side_tangency_and_in_place_rotation(scene):
    sweep, grid, _ = scene
    assert sweep.update(obstacle(grid, 10, 4, 100))
    # Lower left (.4,.1). A circumscribed square would reject (.36,.06).
    assert sweep((.36, .06), (.36, .06))
    assert not sweep((.36, .07), (.36, .07))
    assert not sweep((0., .05), (.85, .05))
    assert not sweep((.2, .22), (.52, -.02))
    assert not sweep((-.05, .1), (.8, .1))
    assert not sweep((math.nan, 0.), (.1, .1))


def test_float32_envelope_includes_boundary_beyond_decimal_grid(scene):
    sweep, grid, _ = scene
    grid = replace(grid, resolution=.05000000074505806)
    assert sweep.update(obstacle(grid, 10, 5, 100))
    # Decimal row 5 ends at .2, float32 ends at .20000000447...
    assert not sweep((0., .250000002), (.85, .250000002))
    assert sweep((0., .25000001), (.85, .25000001))


@pytest.mark.parametrize('changes', [
    dict(frame_id='odom'), dict(revision='other'), dict(stamp=9.82), dict(stamp=10.01),
    dict(width=25), dict(height=0), dict(origin=(-.1, -.1, .01)), dict(resolution=.1),
    dict(data=()), dict(data=(False,)*(24*22)), dict(data=(101,)*(24*22)),
    dict(layer='inflated'), dict(data=(-2,)*(24*22)),
])
def test_broken_grid_cannot_fall_back_or_resume(scene, changes):
    sweep, grid, now = scene
    assert sweep.update(replace(grid, stamp=9.95))
    assert not sweep.update(replace(grid, **changes))
    assert not sweep((0., 0.), (.5, .5))
    now[0] += .02
    assert not sweep.update(replace(grid, stamp=now[0]))


@pytest.mark.parametrize('later', [9.99, 10., 10.18])
def test_old_grid_stale_before_replacement_duplicate_or_clock_reversal(scene, later):
    sweep, grid, now = scene
    assert sweep.update(grid)
    now[0] = later
    assert not sweep.update(replace(grid, stamp=later))
    assert not sweep.current()


def test_aging_during_segment_check_fails_closed(source):
    times = iter([10., 10., 10., 10.179999999, 10.18])
    sweep = SweptClearance(*source, radius_m=.05, clock=lambda: next(times))
    assert sweep.update(snapshot(source[1]))
    assert not sweep((0., .0), (.5, .5))


def test_offline_sim_geometry_replay_uses_matching_map_and_scenario(source, tmp_path):
    mapping = source[0].map_yaml
    draft = tmp_path/'draft.json'
    saved = draft_points.load_draft(mapping)
    cells = [(3, 3), (18, 3), (18, 18), (8, 18), (3, 12)]
    points = {name: [saved['x'][x], saved['y'][y], 0.]
              for name, (x, y) in zip(ROUTE, cells)}
    saved['draft']['candidates'] = {key: dict(x_m=x, y_m=y, yaw_rad=yaw)
                                    for key, (x, y, yaw) in points.items()}
    draft.write_text(json.dumps(saved['draft']))
    folders = [tmp_path/'empty', tmp_path/'box']
    for folder, obstacle in zip(folders, [None, [.45, points['HOME'][1], .1, .1]]):
        folder.mkdir()
        for f in (mapping, mapping.with_suffix('.pgm')):
            (folder/f.name).write_bytes(f.read_bytes())
        trace = dict(
            state=dict(mode='SIM', status='DONE', route=ROUTE, index=5, obstacle=obstacle,
                       points=points, resolution=.05, origin=[-.1, -.1]),
            track=[[i, 0., 0., 0., 0.] for i in range(10)],
            legs={name: dict(status=4, end_sample=2*i+2) for i, name in enumerate(ROUTE[1:])},
            plans=[[i, [points[a][:2], points[b][:2]], 2*i+1]
                   for i, (a, b) in enumerate(zip(ROUTE, ROUTE[1:]))])
        (folder/'result.json').write_text(json.dumps(trace))
    result = audit(mapping, draft, folders, radius_m=.05)
    empty, box = result['runs']
    assert result['mode'] == 'SIM' and result['motion_authorized'] is False
    assert empty['plans'] == empty['segments'] == 5 and empty['blocked_plans'] == 0
    assert empty['blocked_if_box_added'] == box['blocked_plans'] == 1
    (folders[1]/'map.yaml').write_bytes(mapping.read_bytes() + b'\n')
    with pytest.raises(ValueError):
        audit(mapping, draft, folders, radius_m=.05)


def test_repeated_segment_reuses_only_valid_geometry(scene, monkeypatch):
    from unittest.mock import Mock
    sweep, grid, now = scene
    check = Mock(wraps=sweep._raster._geometry_free)
    monkeypatch.setattr(sweep._raster, '_geometry_free', check)
    a, b = (0., .1), (.85, .1)
    assert sweep.update(grid) and sweep(a, b)
    now[0] += .05
    assert sweep.update(replace(grid, stamp=now[0])) and sweep(a, b)
    assert check.call_count == 1
    assert not sweep((False, .1), b)
    assert not sweep(list(a), b)
    now[0] += .05
    assert sweep.update(replace(obstacle(grid, 10, 4, -1), stamp=now[0]))
    assert not sweep(a, b) and check.call_count == 2
    assert sweep(a, a)
    now[0] += .181
    assert not sweep(a, a)

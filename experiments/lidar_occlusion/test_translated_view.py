"""Synthetic stationary scans and numerical checks of the projected envelope."""
from copy import deepcopy
import json
import math

import pytest

from .occlusion import wrap
from .translated_view import _project_disk, _tiles, report


def _capture(start=1, changes=None):
    rows = []
    for i in range(10):
        values = [2.] * 360
        for a, r in (changes or {}).items():
            values[180+a] = r
        rows.append(dict(angle_min=-math.pi, angle_increment=math.radians(1.),
                         range_min=.16, range_max=8., stamp_ns=(i+start)*100_000_000,
                         ranges=values))
    return dict(scans=rows, timing={k: dict(time_ready=True) for k in ('/scan', '/odom')})


def test_near_interval_changes_bearing_and_needs_translation():
    ref = _capture(changes={-56: .17, 123: .214})
    old = deepcopy(ref)
    r = report(ref)
    assert ref == old and r['raw_near'] == [20] and r['second_raw_near'] is None
    assert -56 in r['forward']['target_deg'] and 123 in r['reverse']['target_deg']
    for name in ('forward', 'reverse'):
        side = r[name]
        assert side['hypothetical']['baseline_m'] > .0331
        assert side['second_unsupported_deg'] is None
    assert not r['motion_authorized'] and not r['real_evidence']
    assert r['clearance'] == r['behind'] == 'unknown'
    json.dumps(r, allow_nan=False)


def test_projected_disk_bounds_whole_bin_even_across_seam():
    # Project endpoints, intermediate radii, and independent pose errors.
    origin = (.4, 0., .2)
    tiles = list(_tiles(0., (.14, .30), .02, .5))
    for i, tile in enumerate(tiles):
        view = _project_disk(tile, origin, .5)
        for f in (0., .5, 1.):
            d = .14+.16*(i+f)/len(tiles)
            for a in (-1., 0., 1.):
                for t in range(0, 360, 30):
                    x = d*math.cos(math.radians(a))-origin[0]+.02*math.cos(math.radians(t))
                    y = d*math.sin(math.radians(a))-origin[1]+.02*math.sin(math.radians(t))
                    actual = math.degrees(math.atan2(y, x))-origin[2]
                    assert abs(wrap(actual-view.bearing_deg))+.5 <= view.half_deg+1e-10
                    assert view.inner_m <= math.hypot(x, y) <= view.outer_m
    assert _project_disk((.4, 0., .02), origin, 0.) is None


def test_second_uses_actual_returns_and_never_declares_free():
    ref = _capture(changes={-56: .17})
    pose = (-.25, 0., 0.)
    old = _capture(20)
    observed = report(ref, second=old, relative_pose=pose)
    assert -56 not in observed['forward']['second_unsupported_deg']
    assert observed['clearance'] == 'unknown' and observed['behind'] == 'unknown'
    assert not observed['motion_authorized']
    # A single subminimum echo on the transformed beam vetoes, even when
    # all other frames and both flanks have distant returns.
    old['scans'][0]['ranges'][180-28] = .01
    blocked = report(ref, second=old, relative_pose=pose)
    assert -56 in blocked['forward']['second_unsupported_deg']
    assert blocked['second_raw_near'] == 1
    # A rotation around this translated sensor changes the veto direction.
    rotated = report(ref, second=old, relative_pose=(-.25, 0., 90.))
    assert -56 not in rotated['forward']['second_unsupported_deg']


@pytest.mark.parametrize('depth', [None, .35, 8.])
def test_missing_or_shorter_rays_cannot_supply_range(depth):
    ref = _capture(changes={-56: None})
    other = _capture(20, {-28: depth})
    r = report(ref, second=other, relative_pose=(-.25, 0., 0.))
    assert -56 in r['forward']['second_unsupported_deg']


def test_same_pose_windows_cannot_fill_each_others_gaps():
    ref = _capture(changes={0: .21})
    repeated = _capture(20, {a: None for a in range(-180, 180)})
    r = report(ref, repeat=[repeated])
    assert r['raw_near'] == [10, 0]
    assert 0 in r['forward']['target_deg'] and r['forward']['hypothetical'] is None
    assert r['reverse']['hypothetical'] is None


@pytest.mark.parametrize('fault', ['no_pose', 'no_second', 'no_parallax', 'nan', 'replay',
                                    'expired', 'same_time', 'motion', 'repeated_window'])
def test_unsuitable_second_view(fault):
    ref, second = _capture(), _capture(20)
    options = {'second': second, 'relative_pose': (.25, 0., 0.)}
    if fault == 'no_pose':
        del options['relative_pose']
    elif fault == 'no_second':
        del options['second']
    elif fault == 'no_parallax':
        options['relative_pose'] = (.02, 0., 60.)
    elif fault == 'nan':
        options['relative_pose'] = (.2, math.nan, 0.)
    elif fault == 'replay':
        second['source'] = 'OFFLINE_REPLAY'
    elif fault == 'expired':
        ref['timing']['/odom']['time_ready'] = False
    elif fault == 'same_time':
        options['second'] = _capture(10)
    elif fault == 'motion':
        second['motion_authorized'] = True
    elif fault == 'repeated_window':
        options['repeat'] = [ref]
    with pytest.raises(ValueError):
        report(ref, **options)


def test_measured_footprint_changes_near_interval_under_same_readings():
    ref = _capture(changes={0: .17})
    nominal = report(ref)
    assert 0 in nominal['forward']['target_deg']
    larger = report(ref, radius_m=.34, offset_m=(0., 0.))
    assert larger['model']['radius_m'] == .34
    assert 0 not in larger['forward']['target_deg']
    assert larger['forward']['hypothetical'] is None
    assert larger['raw_near'] == [10] and larger['clearance'] == 'unknown'
    with pytest.raises(ValueError):
        report(ref, radius_m=.08)


def test_joint_survey_combines_missed_front_and_rear_without_clearing_them():
    view = report(_capture(changes={-62: None}), repeat=[_capture(20, {128: None})],
                  joint_survey=True)
    survey = view['joint_survey']
    assert survey['no_direct_near_deg'] == [-62, 128]
    assert survey['hypothetical']['baseline_m'] > .02
    assert -62 in view['forward']['second_unresolved_deg']
    assert 128 in view['reverse']['second_unresolved_deg']
    assert not view['motion_authorized'] and view['clearance'] == 'unknown'
    assert view['second_parallax'] is None


def test_joint_survey_needs_recurrent_background_in_every_window():
    a = _capture(changes={-62: None, 128: None})
    b = _capture(20, {-62: None, 128: None})
    for row in b['scans'][5:]:
        row['ranges'] = [4. if r else r for r in row['ranges']]
    survey = report(a, repeat=[b], joint_survey=True)['joint_survey']
    assert survey['hypothetical'] is None
    assert survey['all_near_hypothetical'] is None
    assert report(_capture(), joint_survey=True)['joint_survey']['hypothetical'] is None

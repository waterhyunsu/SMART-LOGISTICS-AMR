"""Offline artificial captures. No DDS graph, device or motion."""
from copy import deepcopy
import json
import math

import pytest

from .reobserve import report


def capture(start, changes):
    scans = []
    for i in range(10):
        values = [2.] * 360
        for a, r in changes.items():
            values[180+a] = r
        scans.append(dict(angle_min=-math.pi, angle_increment=math.radians(1.),
                          range_min=.16, range_max=8., stamp_ns=(i+start)*100_000_000,
                          ranges=values))
    return dict(scans=scans, timing={k: dict(time_ready=True) for k in ('/scan', '/odom')})


def plan(ref, **options):
    defaults = dict(distance_m=.75, offset_m=(0., 0.), position_error_m=0., yaw_error_deg=0.)
    return report(ref, **(defaults | options))


def test_only_hypotheses_without_new_evidence_and_no_near_erasure():
    ref = capture(1, {-49: None, 128: .1})
    original = deepcopy(ref)
    result = plan(ref)
    assert ref == original and result['no_direct_deg'] == [-49, 128]
    for target in result['targets']:
        assert target['candidate']['yaw_deg'] == 2
        assert target['second'] is None and target['behind'] == 'unknown'
    assert not result['motion_authorized']
    json.dumps(result, allow_nan=False)


def test_foreground_even_beyond_30cm_or_a_single_near_echo_blocks_a_candidate():
    ref = capture(1, {0: None, -2: .4})
    ref['scans'][-1]['ranges'][182] = .01
    assert plan(ref, max_yaw_deg=2)['targets'][0]['candidate'] is None


def test_offset_and_uncertainty_project_original_target_not_a_fixed_bearing():
    ref = capture(1, {0: None})
    # Laser behind pivot. Positive rotation displaces it to the right.
    candidate = plan(ref, offset_m=(-.25, 0.))['targets'][0]['candidate']
    yaw = math.radians(candidate['yaw_deg'])
    assert candidate['bearing_deg'] == pytest.approx(
        math.degrees(math.atan2(-.5*math.sin(yaw), .5*math.cos(yaw)+.25)))
    assert candidate['distance_m'] < .75
    assert plan(ref, position_error_m=.1)['targets'][0]['candidate'] is None
    assert plan(ref, yaw_error_deg=8.)['targets'][0]['candidate'] is None


def test_wrapped_target_avoids_post_band_and_missing_bins():
    ref = capture(1, {-180: None, -179: None, -53: None})
    result = plan(ref, bearings_deg=[-180, -53])
    seam, right = result['targets']
    assert seam['candidate']['bearing_deg'] == pytest.approx(178)
    assert right['candidate']['yaw_deg'] < 0


def test_new_laser_origin_and_range_decide_whether_the_target_is_seen():
    ref = capture(1, {0: None})
    # New origin moved right .75 m, so the old target is now at +45°, 1.06 m.
    second = capture(20, {0: None})
    for i, r in enumerate((.01, .8, 1.06, None, 8., 0.)):
        second['scans'][i]['ranges'][225] = r
    result = plan(ref, second=second, relative_pose=(0, -.75, 0))
    target, = result['targets']
    measured = target['second']
    assert measured['bearing_deg'] == pytest.approx(45.)
    assert measured['distance_m'] == pytest.approx(math.sqrt(2)*.75)
    assert measured['frames'] == dict(foreground=2, target_band=1, unknown=3, beyond=4)
    assert target['behind'] == 'unknown' and not result['motion_authorized']


def test_no_credit_for_far_flanks_or_unverified_projection():
    ref = capture(1, {0: None})
    second = capture(20, {-5: None})
    target, = plan(ref, second=second, relative_pose=(0, 0, 5))['targets']
    assert target['second']['frames']['unknown'] == 10
    target, = plan(ref, second=second, relative_pose=(.2, 0, 0))['targets']
    assert target['second']['frames']['unknown'] == 10


@pytest.mark.parametrize('fault', ['same_pose', 'overlap', 'stale', 'missing_timing', 'future',
                                    'wrong_frame', 'partial', 'too_few', 'invalid_range'])
def test_unusable_second_view(fault):
    ref, second = capture(1, {0: None}), capture(20, {})
    pose = (0., 0., 4.)
    scans = second['scans']
    if fault == 'same_pose':
        pose = (0., 0., 360.)
    elif fault == 'overlap':
        second = capture(10, {})
    elif fault == 'stale':
        scans[-1]['stamp_ns'] += 80_000_000
    elif fault == 'missing_timing':
        del ref['timing']
    elif fault == 'future':
        second['timing']['/scan']['time_ready'] = False
    elif fault == 'wrong_frame':
        scans[0]['frame_id'] = 'odom'
    elif fault == 'partial':
        scans[0]['ranges'] = [1.] * 90
    elif fault == 'too_few':
        scans.pop()
    elif fault == 'invalid_range':
        scans[0]['ranges'][0] = True
    with pytest.raises(ValueError):
        plan(ref, second=second, relative_pose=pose)


@pytest.mark.parametrize('options', [
    dict(offset_m=(True, 1)), dict(distance_m=math.nan), dict(position_error_m=-1),
    dict(yaw_error_deg=math.inf), dict(bearings_deg=[180]), dict(max_yaw_deg=0),
    dict(relative_pose=(0., 0., 4.)), dict(second=capture(20, {})),
])
def test_invalid_inputs(options):
    with pytest.raises(ValueError):
        plan(capture(1, {0: None}), **options)


def test_complete_sweeps_may_still_lack_several_bearings_at_the_seam():
    ref = capture(1, {})
    for row in ref['scans']:
        row['ranges'] = row['ranges'][:-5]
    result = plan(ref)
    assert result['no_direct_deg'] == list(range(175, 180))
    assert all(t['candidate'] for t in result['targets'])


def test_uncertainty_margin_alone_never_supplies_a_missing_centre_beam():
    # New 2°-pitch scans look to either side of the old target at -5°.
    ref, second = capture(1, {0: None}), capture(20, {})
    for row in second['scans']:
        row.update(angle_increment=math.radians(2.), ranges=[2.]*180)
    target, = plan(ref, second=second, relative_pose=(0., 0., 5.),
                   yaw_error_deg=1.)['targets']
    assert target['second']['frames'] == {'unknown': 10}


def test_timing_failure_labels_hypotheses_without_accepting_a_second_view():
    ref = capture(1, {0: None})
    ref['timing']['/odom']['time_ready'] = False
    assert plan(ref)['timing_ready'] is False
    assert plan(ref)['targets'][0]['second'] is None


def test_sparse_angular_grid_uses_sampled_denominator_and_requires_both_halves():
    ref = capture(1, {})
    # 1.5° beam pitch and changing phase sample each 1° bin in 2/3 of sweeps.
    rows = ref['scans']
    rows += deepcopy(rows)
    for i, row in enumerate(rows):
        start = -180. + (i % 3)*.5 + .1
        row.update(angle_min=math.radians(start), angle_increment=math.radians(1.5),
                   stamp_ns=(i+1)*100_000_000,
                   ranges=[None if round(start+j*1.5) == 0 else 2. for j in range(240)])
    assert plan(ref)['common_yaw_deg'] == 2
    for row in rows[10:]:
        for j in range(240):
            if abs(round(math.degrees(row['angle_min']) + j*1.5)) == 2:
                row['ranges'][j] = None
    assert plan(ref, max_yaw_deg=2)['common_yaw_deg'] is None


def test_common_yaw_is_a_set_intersection_in_order_of_hypothetical_change():
    # A different foreground forces each target to prefer the opposite side.
    ref = capture(1, {0: None, 2: .4, 20: None, 18: .4})
    result = plan(ref, max_yaw_deg=4)
    assert [t['candidate']['yaw_deg'] for t in result['targets']] == [2, -2]
    assert result['common_candidates_deg'] == [4, -4]
    assert result['common_yaw_deg'] == 4
    assert plan(ref, max_yaw_deg=3)['common_yaw_deg'] is None


def test_sparse_late_sweeps_cannot_reuse_early_support_alone():
    ref = capture(1, {0: None})
    late = capture(11, {})
    # Even bins near the missing centre have 100% direct-only on sampled
    # sweeps, but are not sampled in the second half.
    for row in late['scans']:
        row.update(angle_min=math.radians(-179.), angle_increment=math.radians(2.),
                   ranges=[2.]*180)
    ref['scans'].extend(late['scans'])
    assert plan(ref)['targets'][0]['candidate'] is None


def test_recheck_preserves_near_elsewhere_and_rejects_out_of_range_target_band():
    ref, second = capture(1, {0: None}), capture(20, {100: .1, -5: .75})
    for row in second['scans']:
        row.update(range_max=.751)
    result = plan(ref, second=second, relative_pose=(0., 0., 5.))
    assert result['second_raw_near'] == 10
    assert result['targets'][0]['second']['frames'] == {'unknown': 10}


@pytest.mark.parametrize('depth', [8., 9.491])
def test_ld08_header_cannot_extend_visibility_or_reobservation(depth):
    ref, second = capture(1, {0: None, -2: depth}), capture(20, {-5: depth})
    for row in ref['scans'] + second['scans']:
        row.update(range_min=0., range_max=100.)
    result = plan(ref, bearings_deg=[0], max_yaw_deg=2, second=second,
                  relative_pose=(0., 0., 5.))
    assert -2 in result['no_direct_deg']
    assert result['targets'][0]['candidate']['yaw_deg'] == -2
    assert result['targets'][0]['second']['frames'] == {'unknown': 10}

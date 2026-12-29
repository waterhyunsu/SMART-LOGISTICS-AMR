"""Artificial pairs and windows. No sensor driver or captured data."""
from math import inf, nan

import pytest

from .occlusion import Scan, Sector, observe
from .recurring import classify, evidence, fit


def frame(bearing=46., distance=.175, *, yaw=0., start=-.5, count=360, changes=None):
    rays = [2.] * count
    index = int(round((bearing - .5 - start) % 360))
    rays[index] = rays[(index + 1) % count] = distance
    for i, value in (changes or {}).items():
        rays[i] = value
    return Scan(yaw, start, 1., tuple(rays), .0)


def window(**kwargs):
    return [frame(**kwargs) for _ in range(10)]


def calibration():
    return fit({'desk': window(), 'floor': window(yaw=75., start=-30.5, count=359)})


def test_sensor_frame_repeat_does_not_modify_obstacle():
    templates = calibration()
    match, = templates
    assert match.bearing_deg == pytest.approx(46.)
    assert match.range_m == pytest.approx(.175)
    assert dict(match.counts) == {'desk': 10, 'floor': 10}
    scan = frame(46., .177, yaw=22., start=-15.5)
    assert classify(scan, templates) == ((61, 62),)
    assert observe(scan, Sector(68., 1.), (), .30).state == 'obstacle'
    assert scan.ranges[61:63] == (.177, .177)


def test_angle_and_range_both_required():
    for options in ({'bearing': 51.}, {'distance': .204}):
        assert classify(frame(**options), calibration()) == ()
        assert fit({'desk': window(), 'floor': window(**options)}) == ()


def test_transient_or_reused_window_cannot_establish_recurrence():
    repeated = window()
    assert not fit({'desk': repeated})
    assert not fit({'desk': repeated, 'floor': repeated[:]})
    assert not fit({'desk': repeated, 'floor': window()[:1] + window(bearing=90.)})
    assert not fit({'desk': repeated, 'floor': []})


@pytest.mark.parametrize('changes', [{45: .22}, {48: .25}, {45: 0.}, {48: inf},
                                     {48: nan}, {47: 2.}, {46: .16, 47: .19}])
def test_near_clusters_missing_flanks_and_large_range_jumps_excluded(changes):
    assert classify(frame(changes=changes), calibration()) == ()


def test_short_arc_and_unbracketed_endpoints_excluded():
    assert classify(frame(count=150), calibration()) == ()
    assert classify(frame(count=359, start=45.5), calibration()) == ()
    assert classify(frame(start=46.5), calibration()) == ()


def test_sensor_angle_wrap_is_distinct_from_index_wrap():
    templates = fit({'desk': window(bearing=180.), 'floor': window(bearing=181.)})
    assert len(templates) == 1
    assert classify(frame(179.), templates) == ((179, 180),)


def test_two_disjoint_pairs_survive_background_change():
    options = {300: .152, 301: .155}
    templates = fit({'desk': window(changes=options),
                     'floor': window(changes={**options, 45: .51, 48: 1.2})})
    assert len(templates) == 2
    assert classify(frame(changes=options), templates) == ((46, 47), (300, 301))
    assert classify(frame(changes=options), iter(templates)) == ((46, 47), (300, 301))


def test_mixed_frame_preserves_unclassified_returns():
    scan = frame(changes={75: .18, 110: .15, 111: .16, 112: nan,
                          210: .19, 211: .19, 212: .19})
    proof = evidence(scan, calibration())
    assert proof.candidates == ((46, 47),)
    assert proof.single == (75,)
    assert proof.unknown_neighbor == (110, 111)
    assert proof.other == (210, 211, 212)
    assert proof.near == (46, 47, 75, 110, 111, 210, 211, 212)


def test_boundary_pairs_are_not_joined_or_discarded():
    scan = frame(changes={0: .19, 1: .19, 358: .20, 359: .20})
    result = evidence(scan, calibration())
    assert result.other == (0, 1, 358, 359)
    assert result.near == (0, 1, 46, 47, 358, 359)


@pytest.mark.parametrize('gap', [45, 48])
@pytest.mark.parametrize('missing', [0., inf, nan])
def test_shadow_pair_labels_but_preserves_veto(gap, missing):
    from .recurring import shadow_pairs
    templates = calibration()
    scan = frame(changes={gap: missing})
    before = scan.ranges
    pair, = shadow_pairs(scan, templates)
    assert pair.beams == (46, 47) and pair.missing == (gap,)
    assert scan.ranges is before and evidence(scan, templates).near == (46, 47)
    assert not classify(scan, templates)
    assert not fit({'first': window(changes={gap: missing}), 'second': window()})


@pytest.mark.parametrize('changes', [
    {i: 0. for i in range(37, 46)}, {44: .20}, {45: .01}, {46: .165, 47: .18},
    {46: .19}, {47: .12}, {48: .22}, {48: inf}, {45: -1.},
])
def test_shadow_pair_rejects_obstacles_or_wider_uncertainty(changes):
    from .recurring import shadow_pairs
    assert not shadow_pairs(frame(changes={45: inf, **changes}), calibration())


def test_shadow_retains_whole_gap_and_never_bridges_a_positive_echo():
    from .recurring import shadow_pairs
    missing = dict.fromkeys(range(41, 46), nan)
    template = calibration()
    pair, = shadow_pairs(frame(changes=missing), template)
    assert pair.missing == tuple(range(41, 46))
    for i in missing:
        assert not shadow_pairs(frame(changes={**missing, i: .14}), template)
    assert not shadow_pairs(frame(changes=missing), template * 2)


def test_fixed_shadow_needs_three_windows_next_to_measured_pairs():
    from .recurring import fixed_shadows
    templates = calibration()
    scans = [frame(changes={44: nan, 45: nan}) for _ in range(90)]
    shadow, = fixed_shadows(scans, templates)
    assert shadow.degrees == (43, 44, 45) and shadow.windows == 3
    assert not fixed_shadows(scans[:-1], templates)
    assert not fixed_shadows([scans[0]]*90, templates)
    assert not fixed_shadows(scans[:60] + window()*3, templates)
    assert not fixed_shadows(scans[:60] + [frame() for _ in range(30)], templates)
    assert not fixed_shadows([frame(changes={46: nan, 47: nan}) for _ in scans], templates)


def test_intermittent_echo_requires_independently_persistent_blindness():
    from .recurring import fixed_shadows
    scans = [frame(changes={45: nan} if i % 30 < 6 else {45: nan, 46: nan, 47: nan})
             for i in range(90)]
    assert fixed_shadows(scans, calibration())
    scans[:10] = [frame() for _ in range(10)]
    assert not fixed_shadows(scans, calibration())


@pytest.mark.parametrize("distance", [.25, .75, 1.15])
def test_target_in_previously_blind_flank_is_not_a_post(distance):
    """A real return inside yesterday's shadow must supersede missing data."""
    from .recurring import shadow_pairs
    templates = calibration()
    missing = dict.fromkeys(range(41, 46), nan)
    blind = frame(changes=missing)
    pair, = shadow_pairs(blind, templates)
    for index in pair.missing:
        scan = frame(changes={**missing, index: distance})
        labelled = {i for p in shadow_pairs(scan, templates) for i in p.beams}
        labelled.update(i for p in classify(scan, templates) for i in p)
        assert index not in labelled
        assert scan.ranges[index] == distance
        if distance == .25:
            assert index in evidence(scan, templates).near


def test_stationary_labels_keep_obstacle_and_gap():
    from .recurring import stationary_labels
    scan = frame(changes={48: 0., 51: .25, 80: .01})
    labels = stationary_labels(scan, iter(calibration()))
    assert labels['raw_near'] == (46, 47, 51, 80)
    assert labels['pairs'] == ()
    assert labels['shadow_pairs'] == (((46, 47), (48,)),)
    assert labels['unexplained'] == (51, 80)
    assert scan.ranges[48] == 0.
    assert stationary_labels(scan, ())['unexplained'] == labels['raw_near']


def test_residual_history_is_not_a_mask():
    from .recurring import ResidualHistory, stationary_labels
    scan = frame(changes={47: 0., 48: .175, 55: .25})
    labels = stationary_labels(scan, calibration())
    windows = {'a': window(), 'b': window(yaw=25.)}
    assert ResidualHistory(windows).support(scan, calibration()) == {
        46: {'a': 10, 'b': 10}, 48: {'a': 10, 'b': 10}}
    assert labels['unexplained'] == (46, 48, 55)
    assert not ResidualHistory({'a': window()}).support(scan, ())
    assert not ResidualHistory({'a': window(), 'b': window()[:4]}).support(scan, ())
    with pytest.raises(ValueError):
        ResidualHistory({'a': windows['a'], 'b': windows['a']})
    with pytest.raises(ValueError):
        ResidualHistory({'a': [scan]}).support(scan, ())


def test_history_rejects_partial_sweeps_and_under_range():
    from dataclasses import replace
    from .recurring import ResidualHistory
    history = ResidualHistory({'a': window(), 'b': window()})
    assert not history.support(frame(count=120), ())
    assert not history.support(replace(frame(), minimum=.18), ())
    partial = ResidualHistory({'a': window(), 'b': window(count=120)})
    assert not partial.support(frame(), ())


def test_post_labels_do_not_clear_or_bridge_ranges():
    from .recurring import post_labels_1228, stationary_labels

    rays = [inf]*360
    for i, r in [(304, .155), (57, .163), (120, .164), (123, .195),
                 (124, .180), (122, .214), (305, .74), (306, 1.1), (303, .25),
                 (56, nan), (160, .163)]:
        rays[i] = r
    scan = Scan(0., 0., 1., tuple(rays), .16)
    before = stationary_labels(scan, ())
    assert post_labels_1228(scan) == {304: 'front_right', 57: 'front_left',
                                      120: 'rear_left', 123: 'rear_left'}
    assert scan.ranges == tuple(rays)
    assert stationary_labels(scan, ()) == before
    assert set(before['raw_near']) == {304, 57, 120, 123, 124, 122, 303, 160}


def test_post_view_cannot_clear_a_blind_centre():
    from .recurring import post_views_1228
    rays = [2.]*360
    rays[304] = .158
    for side in (.74, 1.1, .25, .15, inf, nan):
        rays[292] = side
        view = post_views_1228(Scan(0., 0., 1., tuple(rays), .16))['front_right']
        assert view.behind == 'unknown' and view.candidates == (304,)
        assert view.other_near == ((292,) if side <= .30 else ())
        assert view.nearby_surface_m == (side if .16 <= side <= 2. else 2.)
    with pytest.raises(ValueError):
        post_views_1228(frame(), flank_deg=nan)


def test_shadow_flanks_do_not_fill_centre():
    from .recurring import shadow_evidence_1228
    rays = [inf]*360
    rays[304], rays[297], rays[311] = .158, .74, 1.1
    for r, count in ((nan, 0), (inf, 0), (.214, 1), (1.1, 1)):
        rays[305] = r
        e = shadow_evidence_1228(Scan(0., 0., 1., tuple(rays), .16))['front_right']
        assert (e.left_m, e.right_m) == (1.1, .74)
        assert (e.centre_samples, e.centre_returns) == (5, count)
        assert e.view.behind == 'unknown'
        assert e.view.other_near == ((305,) if r == .214 else ())


def test_two_residuals_stay_blocking():
    from .recurring import post_labels_1228, post_residuals_1228, post_views_1228
    rays = [inf]*360
    rays[57:59] = [.164, .162]
    rays[121:124] = [.164, 1.782, .213]
    rays[90] = .164
    s = Scan(0., 0., 1., tuple(rays), .16)
    assert post_residuals_1228(s) == {
        57: 'adjacent_similar_unverified', 90: 'unexplained',
        123: 'separate_return_unverified'}
    assert set(post_labels_1228(s)) == {58, 121}
    assert post_views_1228(s)['front_left'].other_near == (57,)
    assert post_views_1228(s)['rear_left'].other_near == (123,)


def test_outer_residual_and_separated_depth_never_clear_a_ray():
    from .recurring import (post_offset_mm_1228, post_labels_1228,
                            post_residuals_1228, stationary_labels)
    rays = [inf]*360
    rays[57], rays[124] = .164, .213
    scan = Scan(0., 0., 1., tuple(rays), .16)
    assert post_offset_mm_1228(57, 164) == 1
    assert post_offset_mm_1228(124, 213) == 17
    assert post_offset_mm_1228(57, 161) == -1
    assert post_offset_mm_1228(55, 164) is None
    assert not post_labels_1228(scan)
    assert post_residuals_1228(scan) == {
        57: 'outer_boundary_unverified', 124: 'unexplained'}
    assert stationary_labels(scan, ())['raw_near'] == (57, 124)
    for i in (57, 124):
        assert observe(scan, Sector(i, 1.), (), .30).state == 'obstacle'


def test_cross_record_residuals_keep_both_distances_and_single_hits():
    from .recurring import compare_residuals_1229
    a = {(123, 180): 1, (124, 214): 5}
    b = {(-54, 174): 1, (123, 179): 3, (123, 214): 1, (124, 214): 1}
    before = a.copy(), b.copy()
    result = compare_residuals_1229({'first': a, 'second': b})
    assert result['first'] == (a, {})
    assert result['second'] == ({(123, 179): 3, (123, 214): 1, (124, 214): 1},
                                {(-54, 174): 1})
    assert (a, b) == before
    assert compare_residuals_1229({'single': a})['single'] == ({}, a)
    with pytest.raises(ValueError):
        compare_residuals_1229({'a': a, 'copy': a})


@pytest.mark.parametrize('hit', [(57, 163), (57, 164), (57, 301), (-181, 165)])
def test_cross_record_residuals_reject_bad_bins(hit):
    from .recurring import compare_residuals_1229
    with pytest.raises(ValueError):
        compare_residuals_1229({'record': {hit: 1}})

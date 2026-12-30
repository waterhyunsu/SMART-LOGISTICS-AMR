"""Invented geometry. No hardware interfaces or private scans."""
from array import array
from math import cos, inf, isnan, nan, radians, sin
from types import SimpleNamespace

import pytest

from .occlusion import Scan, Sector, detect_fixed
from .supports import Support, review


def post_at(deg=120, radius=.003):
    return Support(.167 * cos(radians(deg)), .167 * sin(radians(deg)), 2 * radius)


def frame(*rays, start=118.5, yaw=0):
    return Scan(yaw, start, 1.5, rays)


def test_matching_support_leaves_unknown_and_keeps_raw_scan():
    original = frame(2., .164, 2.)
    result = review(original, (post_at(),))
    assert result.self_hits == (1,)
    assert result.observe(Sector(120, 0), 1.).state == 'unknown'
    assert isnan(result.view.ranges[1])
    assert original.ranges[1] == .164
    assert not result.motion_authorized


def test_unmeasured_pair_is_only_a_candidate():
    scan = frame(2., .163, .185, 2., start=119.7)
    result = review(scan)
    assert result.candidate_pair == (1, 2)
    assert not result.self_hits
    assert result.view == scan
    assert result.observe(Sector(122, 1.5), .50).state == 'obstacle'


def test_two_beams_apart_and_nearby_object():
    scan = frame(2., .164, 2., .187, 2., start=118.9)
    assert review(scan).candidate_pair == (1, 3)
    scan = frame(2., .164, .21, .187, 2., start=118.9)
    assert not review(scan).candidate_pair
    assert review(scan, (post_at(120.4),)).observe(Sector(121, 3), 1.).nearest_m == .164


def test_third_return_does_not_remove_pair_protection():
    scan = frame(2., .164, 2., .187, 2., .18, start=118.9)
    result = review(scan, (post_at(120.4),))
    assert result.candidate_pair == (1, 3)
    assert result.self_hits == ()
    assert result.observe(Sector(120.4, .1), 1.).state == 'obstacle'


@pytest.mark.parametrize('r', [.16, .163, .171, .185, .3, .7])
def test_other_ranges_at_same_bearing_are_not_deleted(r):
    result = review(frame(2., r, 2.), (post_at(),))
    assert result.observe(Sector(120, 0), 1.).nearest_m == r
    assert result.self_hits == ()


def test_no_free_space_behind_post_even_when_background_returns():
    result = review(frame(2., 2., 2.), (post_at(),))
    assert result.observe(Sector(120, 0), .8).state == 'unknown'
    assert result.observe(Sector(121.5, 0), .8).state == 'observed'


def test_frame_motion_and_shifted_first_beam():
    shifted = frame(2., .164, 2., 2., start=117., yaw=22)
    assert not review(shifted, (post_at(),)).self_hits
    scan = frame(2., 2., .164, 2., start=117., yaw=22)
    result = review(scan, (post_at(),))
    assert result.self_hits == (2,)
    assert result.observe(Sector(142, .1), .6).state == 'unknown'


@pytest.mark.parametrize('neighbor', [.159, .164, .26, 0., nan, inf, 8.])
def test_unexplained_neighbor_or_invalid_ray_keeps_return(neighbor):
    assert not review(frame(2., .164, neighbor), (post_at(),)).self_hits


def test_ld08_metadata_does_not_extend_the_measured_flank_range():
    scan = Scan(0., 118.5, 1.5, (2., .164, 8.2), minimum=0., maximum=100.)
    assert not review(scan, (post_at(),)).self_hits


def test_unmeasured_member_of_pair_stays_obstacle():
    scan = frame(2., .164, .186, 2., start=119.4)
    result = review(scan, (post_at(120.9),))
    assert result.candidate_pair == (1, 2)
    assert result.self_hits == ()
    assert result.observe(Sector(122, 2), .5).state == 'obstacle'


def test_edge_of_partial_scan_and_full_turn_seam():
    assert not review(frame(.164, 2., start=0), (post_at(0),)).self_hits
    rays = (.164,) + (2.,)*239
    assert review(frame(*rays, start=0), (post_at(0),)).self_hits == (0,)
    assert not review(frame(*rays[:-1], .2, start=0), (post_at(0),)).self_hits


def laser(values, start=0., step=1.5, minimum=0.):
    a, b, delta, low = array('f', [radians(start), radians(start+(len(values)-1)*step),
                                   radians(step), minimum])
    return SimpleNamespace(angle_min=a, angle_max=b, angle_increment=delta,
                           range_min=low, range_max=8., ranges=array('f', values))


def test_float32_measured_full_turn_and_pair_crossing_scan_boundary():
    rays = [2.] * 240
    rays[238], rays[0] = .164, .186
    for scan in (frame(*rays, start=122.8), Scan.from_laserscan(laser(rays, 122.8))):
        result = review(scan, (post_at(119.8),))
        assert result.candidate_pair == (238, 0)
        assert result.view is scan and not result.self_hits
        for index in result.candidate_pair:
            assert result.observe(Sector(scan.angle(index), .01), .30).state == 'obstacle'


def test_measured_scan_preserves_float32_endpoints_and_invalid_beams():
    msg = laser([.16, .30, 0., 2., .159, 2.], minimum=.16)
    original = msg.ranges.tolist()
    scan = Scan.from_laserscan(msg, yaw=7)
    result = review(scan)
    assert result.observe(Sector(7, .01), .30).state == 'obstacle'
    assert result.observe(Sector(8.5, .01), .30).state == 'obstacle'
    assert result.observe(Sector(10, .01), .30).state == 'unknown'
    assert result.observe(Sector(13, .01), .30).state == 'unknown'
    assert result.observe(Sector(11.5, .01), .30).state == 'observed'
    assert detect_fixed([scan]*5)[0].half == pytest.approx(2.25, abs=1e-5)
    assert original == msg.ranges.tolist()


def test_zero_minimum_metadata_does_not_erase_positive_near_hits():
    scan = Scan.from_laserscan(laser([0., .08, 2.]))
    assert not scan.valid(0.) and scan.valid(scan.ranges[1])
    assert review(scan).observe(Sector(1.5, .01), .30).state == 'obstacle'


def test_support_review_includes_float32_160mm_but_preserves_300mm_neighbor():
    support = Support(.163, 0., .006)
    isolated = Scan.from_laserscan(laser([2., .16, 2.], -1.5, minimum=.16))
    assert review(isolated, [support]).self_hits == (1,)
    close = Scan.from_laserscan(laser([2., .16, .30], -1.5, minimum=.16))
    assert review(close, [support]).view is close


def test_measurement_converter_rejects_duplicate_endpoints_and_bad_last_bearing():
    with pytest.raises(ValueError):
        Scan.from_laserscan(laser([2.]*241))
    msg = laser([2.] * 240)
    msg.angle_max += .2
    with pytest.raises(ValueError):
        Scan.from_laserscan(msg)


def test_nonuniform_seam_uses_actual_first_and_last_bearings():
    # 239 beams, 238 intervals. A fictitious 240th ray would exceed 360°.
    step = 359.0 / 238
    m = laser([2., .185] + [2.] * 236 + [.163], start=121.5, step=step)
    scan = Scan.from_laserscan(m)
    assert scan.full_turn
    assert scan.suspect_at(scan.angle(238), .30)
    assert not scan.suspect_at(scan.angle(0), .30)
    assert review(scan).candidate_pair == (238, 1)
    seam, = scan.gaps(lambda i: i in (238, 0))
    assert seam.center == pytest.approx(121., abs=1e-4)
    assert seam.half == pytest.approx((1. + step) / 2, abs=1e-4)
    m.angle_max = m.angle_min + radians(360.2)
    with pytest.raises(ValueError):
        Scan.from_laserscan(m)


@pytest.mark.parametrize('args', [(0, 0, .006), (nan, .16, .006), (.17, .1, 0),
                                  (.17, .1, inf), (.18, .1, .2), (9, 14, 6)])
def test_bad_dimensions(args):
    with pytest.raises(ValueError):
        Support(*args)


def test_unverified_returns_and_sensor_limits_keep_the_raw_evidence():
    values = [2., .154, .164, 2., .30, 0., nan, inf, .31]
    result = review(Scan(0., 53., 1.5, values, minimum=0.))
    values[1] = 2.
    assert result.raw is result.view
    assert result.raw.ranges[1] == .154
    assert result.near_hits == (1, 2, 4)
    assert not result.self_hits and not result.ambiguous_hits
    assert result.observe(Sector(54.5, 0), .30).nearest_m == .154


def test_estimated_shadow_does_not_identify_an_object():
    shadow = Sector(-54, 2)
    scan = frame(2., .16, 2., start=304.5)
    result = review(scan, shadows=[shadow])
    assert result.near_hits == (1,) and not result.self_hits
    assert result.observe(Sector(-54, 0.), .30).state == 'obstacle'
    assert result.observe(Sector(-52.5, 0.), .30).state == 'unknown'


def test_reported_short_range_below_model_floor_is_retained():
    scan = Scan(0., -1.5, 1.5, (2., .157, 2.), minimum=0.)
    result = review(scan, [Support(.158, 0., .006, uncertainty_m=.001)])
    assert result.ambiguous_hits == result.near_hits == (1,)
    assert result.view is result.raw is scan
    assert result.observe(Sector(0., 0.), .30).nearest_m == .157


def test_depth_cap_starts_at_the_earliest_possible_face():
    surveyed = Support(.20, 0., .020, uncertainty_m=.002)
    assert surveyed.contains_return(0., .198)
    assert not surveyed.contains_return(0., .199)


def test_position_uncertainty_shrinks_matches_and_expands_shadow():
    exact = Support(.17, 0., .008)
    measured = Support(.17, 0., .008, uncertainty_m=.001)
    # Nominal face at 166 mm. A return there might precede the actual face.
    front = frame(2., .166, 2., start=-1.5)
    assert review(front, [exact]).self_hits == (1,)
    result = review(front, [measured])
    assert result.ambiguous_hits == (1,)
    assert result.raw is result.view is front
    assert result.observe(Sector(0., 0.), .30).nearest_m == .166
    inside = frame(2., .168, 2., start=-1.5)
    result = review(inside, [measured])
    assert result.raw is inside and result.near_hits == (1,)
    assert result.self_hits == (1,) and not result.ambiguous_hits
    assert result.observe(Sector(0., 0.), .30).state == 'unknown'
    assert result.observe(Sector(1.5, 0.), .30).state == 'unknown'
    assert review(inside, [exact]).observe(Sector(1.5, 0.), .30).state == 'observed'


def test_grazing_ray_and_conflicting_survey_keep_obstacles():
    measured = Support(.17, 0., .008, uncertainty_m=.001)
    grazing = frame(2., .17, 2., start=-.3)  # +1.2°, outside the inner disc.
    assert review(grazing, [measured]).ambiguous_hits == (1,)
    scan = frame(2., .168, 2., start=-1.5)
    possible = Support(.173, 0., .008, uncertainty_m=.002)
    result = review(scan, [measured, possible])
    assert result.ambiguous_hits == (1,)
    assert not result.self_hits and result.view is scan


def test_large_uncertainty_cannot_remove_a_return_or_authorize_a_clear_ray():
    measured = Support(.17, 0., .006, uncertainty_m=.004)
    result = review(frame(2., .17, 2., start=-1.5), [measured])
    assert result.ambiguous_hits == (1,)
    assert not result.self_hits and result.view is result.raw
    assert result.observe(Sector(1.5, 0.), .30).state == 'unknown'


@pytest.mark.parametrize('error', [-.001, nan, inf, .17])
def test_bad_survey_uncertainty(error):
    with pytest.raises(ValueError):
        Support(.17, 0., .006, uncertainty_m=error)

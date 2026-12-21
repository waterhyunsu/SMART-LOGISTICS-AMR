"""Invented geometry. No hardware interfaces or private scans."""
from math import cos, inf, isnan, nan, radians, sin

import pytest

from .occlusion import Scan, Sector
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


@pytest.mark.parametrize('neighbor', [.159, .164, .26, 0., nan, inf])
def test_unexplained_neighbor_or_invalid_ray_keeps_return(neighbor):
    assert not review(frame(2., .164, neighbor), (post_at(),)).self_hits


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


@pytest.mark.parametrize('args', [(0, 0, .006), (nan, .16, .006), (.17, .1, 0),
                                  (.17, .1, inf), (.18, .1, .2), (9, 14, 6)])
def test_bad_dimensions(args):
    with pytest.raises(ValueError):
        Support(*args)

"""Synthetic planar scenes. No ROS, robot, or simulator connections."""
from math import cos, inf, nan, radians, sin

import pytest

from .motion_fusion import MotionFusion, Pose
from .occlusion import Scan


def scan(*gaps, hits=(), minimum=.03):
    depths = [2.] * 360
    for i in gaps:
        depths[i] = nan
    for i, distance in hits:
        depths[i] = distance
    return Scan(123, 0, 1, tuple(depths), minimum)


def add(fusion, frame, t=0., x=0., y=0., yaw=0.):
    fusion.add(frame, t, [Pose(t, x, y, yaw)], now_s=t)


@pytest.mark.parametrize('side', (-1, 1))
def test_turn_requires_an_actual_second_view(side):
    fusion = MotionFusion()
    masked = scan(25*side)
    add(fusion, masked)
    before = fusion.report(now_s=0.)
    assert before['state'] == 'unknown'
    assert before['turn_deg'] == side
    assert before['turn_state'] == 'current'
    assert not before['motion_authorized']
    assert fusion.report(now_s=.01) == before
    add(fusion, masked, .1, yaw=side)
    after = fusion.report(now_s=.1, heading_deg=-side)
    assert 0 < after['counts']['unknown'] < before['counts']['unknown']
    assert after['counts']['recent'] > 0
    add(fusion, masked, .2, yaw=side*8)
    combined = fusion.report(now_s=.2, heading_deg=-side*8)
    assert combined['state'] == 'recent'
    assert not combined['motion_authorized']


@pytest.mark.parametrize('frame', [scan(0), scan(25, 180), scan(25, minimum=.16)])
def test_unseen_rotation_envelope_vetoes_suggestion(frame):
    fusion = MotionFusion()
    add(fusion, frame)
    result = fusion.report(now_s=0.)
    assert result['turn_state'] == 'unknown'
    assert result['turn_deg'] is None


def test_translation_same_world_region_and_expiry():
    fusion = MotionFusion()
    add(fusion, scan(0))
    add(fusion, scan(0), .1)
    assert fusion.report(now_s=.1)['counts']['recent'] == 0
    add(fusion, scan(0), .3, y=.1)
    report = fusion.report(now_s=.3)
    assert report['state'] == 'recent'
    assert not report['motion_authorized']
    add(fusion, scan(0), 1.2, y=.1)
    assert fusion.report(now_s=1.2)['state'] == 'unknown'
    add(fusion, scan(), 1.4, y=.1)
    assert fusion.report(now_s=1.4)['state'] == 'current'


@pytest.mark.parametrize('depth', [.01, .5, .97])
def test_prior_hit_wins_over_mask_and_clear_rays(depth):
    fusion = MotionFusion()
    add(fusion, scan(hits=[(0, depth)]), yaw=90)
    for t, frame in ((.1, scan(0)), (.2, scan())):
        add(fusion, frame, t, yaw=90)
        result = fusion.report(now_s=t)
        assert result['state'] == 'occupied'
        assert result['turn_deg'] is None
        assert not result['motion_authorized']
    add(fusion, scan(), 1.1, yaw=90)
    assert fusion.report(now_s=1.1)['state'] == 'current'


def test_alignment_at_seam_includes_offset_and_translation():
    fusion = MotionFusion()
    poses = [Pose(0., 0., 0., 175), Pose(.1, .04, 0., -175)]
    fusion.add(Scan(0, -1, 1, (nan, .5, nan)), 0., poses,
               time_increment_s=.05, now_s=.1)
    assert fusion.frames[-1].hits[0] == pytest.approx((.02+.064-.5, 0.))
    assert fusion.report(now_s=.1)['state'] == 'occupied'


def test_continuous_scan_motion_keeps_direct_evidence():
    fusion = MotionFusion()
    poses = [Pose(0., 0., 0., 0.), Pose(.1, .01, .01, 5.)]
    fusion.add(scan(25), 0., poses, time_increment_s=.1/359, now_s=.101)
    result = fusion.report(now_s=.101)
    assert result['counts']['current'] > 0
    assert result['counts']['unknown'] > 0
    assert result['turn_deg'] is None
    ox, oy, u, v = fusion.frames[-1].rays[-1]
    a = radians(5)
    assert (ox, oy) == pytest.approx((.01-.064*cos(a), .01-.064*sin(a)))
    assert (u, v) == pytest.approx((cos(radians(4)), sin(radians(4))))


def test_bad_clock_or_pose_rejected_without_mutating_history():
    fusion = MotionFusion()
    add(fusion, scan())
    p = Pose(.1, 0, 0, 0)
    for poses in ([], [p], [p, p], [p, Pose(.4, 0, 0, 0)],
                  [p, Pose(.2, .2, 0, 0)], [p, Pose(.2, 0, 0, 90)]):
        with pytest.raises(ValueError):
            fusion.add(scan(), .1, poses, now_s=.2, time_increment_s=.0002)
    for now in (-1., .5, inf, nan):
        with pytest.raises(ValueError):
            fusion.report(now_s=now)
    for t, now in ((.1, .09), (.1, .5), (0, 0)):
        with pytest.raises(ValueError):
            fusion.add(scan(), t, [p], now_s=now)
    with pytest.raises(ValueError):
        Pose(0, nan, 0, 0)
    assert len(fusion.frames) == 1


def test_invalid_add_blocks_old_report_but_preserves_prior_hit():
    fusion = MotionFusion()
    add(fusion, scan(hits=[(0, .6)]))
    assert fusion.report(now_s=.179)['state'] == 'occupied'
    with pytest.raises(ValueError):
        fusion.report(now_s=.180)
    with pytest.raises(ValueError):
        fusion.add(scan(), .01, [], now_s=.02)
    with pytest.raises(ValueError):
        fusion.report(now_s=.03)
    add(fusion, scan(), .2)
    assert fusion.report(now_s=.2)['state'] == 'occupied'


def test_same_origin_changed_heading_and_sparse_beams():
    fusion = MotionFusion(offset_m=(0., 0.))
    frame = Scan(0, 0, 1.5, (nan,)+(2.,)*239, .03)
    add(fusion, frame)
    add(fusion, frame, .1, yaw=360.)
    assert fusion.report(now_s=.1)['counts']['recent'] == 0
    add(fusion, frame, .2, yaw=8.)
    report = fusion.report(now_s=.2, heading_deg=-8.)
    assert report['counts']['recent'] > 0
    assert report['state'] != 'current'


def test_visibility_mask_cannot_erase_a_body_hit_or_supply_free_space():
    fusion = MotionFusion()
    fusion.add(scan(hits=[(0, .45)]), 0., [Pose(0., 0., 0., 0.)],
               now_s=0., visibility_scan=scan(0))
    report = fusion.report(now_s=0.)
    assert report['counts']['occupied'] == 1
    assert report['state'] == 'occupied'
    fusion.add(scan(), 1.1, [Pose(1.1, 0., 0., 0.)],
               now_s=1.1, visibility_scan=scan(0))
    assert fusion.report(now_s=1.1)['state'] == 'unknown'


def test_visibility_rejects_different_geometry_or_modified_distance():
    from dataclasses import replace

    fusion = MotionFusion()
    body = scan(0, hits=[(10, .5)])
    for changed in (dict(start=1.), dict(step=.9), dict(yaw=90.),
                    dict(minimum=.02), dict(maximum=5.),
                    dict(ranges=body.ranges[:-1]),
                    dict(ranges=scan(hits=[(10, .5)]).ranges),
                    dict(ranges=scan(0, hits=[(10, .49)]).ranges),
                    dict(ranges=scan(0, hits=[(10, inf)]).ranges)):
        with pytest.raises(ValueError):
            fusion.add(body, 0., [Pose(0., 0., 0., 0.)], now_s=0.,
                       visibility_scan=replace(body, **changed))
        with pytest.raises(ValueError):
            fusion.report(now_s=0.)


def test_range_limit_is_not_direct_evidence():
    fusion = MotionFusion()
    add(fusion, Scan(0, 0., 1., (8.,)*360, .03, 8.))
    assert fusion.report(now_s=0.)['state'] == 'unknown'


def test_cannot_roll_back_observation_time():
    f = MotionFusion()
    f.add(scan(), 0., [Pose(0., 0., 0., 0.)], now_s=.15)
    with pytest.raises(ValueError):
        f.add(scan(), .1, [Pose(.1, 0., 0., 0.)], now_s=.11)


@pytest.mark.parametrize('sign', [-1, 1])
def test_four_synthetic_shadows_with_hypothetical_turn(sign):
    # Force the SIM viewpoints to compare visibility, independent of the pivot veto.
    gaps = [i for centre in (56, -56, 123, -123) for i in range(centre-2, centre+3)]
    f = MotionFusion()
    unknown = []
    for i in range(10):
        angle = sign*i*.57
        add(f, scan(*gaps), i*.1, yaw=angle)
        if i in (0, 4, 9):
            result = f.report(now_s=i*.1, heading_deg=-angle)
            unknown.append(result['counts']['unknown'])
            assert result['turn_deg'] is None and not result['motion_authorized']
    assert unknown[0] > unknown[1] > unknown[2] > 0

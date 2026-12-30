"""Archived PC format, synthetic poses only."""
from math import tau
import struct

import pytest

from .motion_replay import angular_gaps, replay


def test_scan_completion_uses_receipt_time_and_never_invents_legacy_timing():
    from .motion_replay import scan_completion

    # 4 rays separated by 1/32 s. The last ray is nominally at +93.75 ms.
    row = dict(stamp_ns=1_000_000_000, time_increment=.03125, ranges=[1.] * 4)
    early = dict(row, received_ns=1_003_000_000)
    exact = dict(row, received_ns=1_093_750_000)
    single = dict(row, received_ns=1_000_000_000, time_increment=0.)
    legacy = dict(stamp_ns=2, ranges=[1.])
    assert scan_completion([early, exact, single, legacy, row]) == {
        'comparable': 3, 'unavailable': 2, 'last_after_receipt': 1,
        'max_lead_ms': 90.75}
    assert scan_completion([legacy])['max_lead_ms'] is None
    with pytest.raises(ValueError):
        scan_completion([dict(early, received_ns=True)])


def test_raw_angular_gaps_distinguish_forward_and_valid_endpoints():
    def frame(stamp, start, size, first=2., last=2.):
        return dict(stamp_ns=stamp, angle_min=start*tau/360, angle_increment=tau/360,
                    range_min=.03, range_max=8., ranges=[first]+[2.]*(size-2)+[last])

    rows = [frame(1, 1., 359), frame(2, 2., 358, first=None),
            frame(3, -90., 357), frame(4, .5, 359, last=8.), frame(5, 0., 360)]
    expected = dict(frames=4, includes_zero_frames=2, valid_endpoint_frames=2,
                    max_deg=3., median_deg=1.5)
    assert angular_gaps(rows) == expected
    assert replay(dict(scans=rows, odometry=[[10, 0., 0., 0.]]))['angular_gaps'] == expected
    assert rows[1]['ranges'][0] is None and rows[3]['ranges'][-1] == 8.


@pytest.mark.parametrize('n', [221, 222, 223, 224, 225, 228])
def test_full_turn_float32_does_not_create_a_seam_gap(n):
    delta, = struct.unpack('f', struct.pack('f', tau/n))
    row = dict(stamp_ns=1, angle_min=0., angle_increment=delta,
               range_min=.03, range_max=8., ranges=[2.] * n)
    assert angular_gaps([row])['frames'] == 0
    assert angular_gaps([dict(row, ranges=row['ranges'][:-1])])['frames'] == 1


def test_alignment_and_motion_replay():
    def frame(stamp):
        return dict(stamp_ns=stamp, angle_min=0., angle_increment=tau/240,
                    range_min=.03, range_max=8., ranges=[None]+[2.]*239)

    data = dict(odometry=[[200000000, 0., 0., 0.], [300000000, .003, 0., 0.]],
                scans=[frame(i*100000000) for i in (1, 2, 3, 4)])
    data['scans'][2]['ranges'][90] = .17
    result = replay(data)
    assert not result['motion_authorized']
    assert result['counts']['no_odom'] == 2
    assert result['counts']['near_frames'] == result['counts']['occupied'] == 1
    data['scans'].reverse()
    with pytest.raises(ValueError):
        replay(data)


def test_unverified_profile_cannot_hide_a_close_target_from_motion_fusion(monkeypatch):
    from . import motion_replay

    stamp = 200_000_000
    row = dict(stamp_ns=stamp, angle_min=0., angle_increment=tau/360,
               range_min=0., range_max=100., ranges=[2.]*360)
    row['ranges'][307] = .160
    original = row['ranges'].copy()
    mask = dict(stamp_ns=stamp, self=[307], masked=[306, 307], motion_authorized=False)
    monkeypatch.setattr(motion_replay, '_split', lambda *args: [mask])
    data = dict(odometry=[[stamp, 0., 0., 0.], [stamp+1, 0., 0., 0.]], scans=[row])
    result = replay(data, audit='audit', profile='unverified')
    assert result['counts']['near_frames'] == 1
    assert result['counts']['occupied'] == 1
    assert row['ranges'] == original and not result['motion_authorized']


def test_last_ray_needs_the_next_odometry_nanosecond():
    from array import array

    # A float32 beam interval gives a last ray at +99,425,997.323... ns.
    stamp = 1_800_000_000_000_000_000
    row = dict(stamp_ns=stamp, angle_min=0., angle_increment=tau/228,
               range_min=.03, range_max=8., ranges=[2.]*227+[.17],
               time_increment=array('f', [.000438])[0], scan_time=.1)
    odom = [[stamp + ns, 0., 0., 0.] for ns in (0, 99_425_997)]
    data = dict(odometry=odom, scans=[row])
    assert replay(data)['counts']['no_odom'] == 1
    odom.append([stamp + 99_425_998, 0., 0., 0.])
    result = replay(data)
    assert result['counts']['occupied'] == 1
    assert not result['motion_authorized']


def test_scan_only_distinguishes_obstacle_loss_from_visibility(monkeypatch):
    from . import motion_replay

    def frame(stamp, n=360):
        return dict(stamp_ns=stamp, angle_min=0., angle_increment=tau/360,
                    range_min=.03, range_max=8., ranges=[2.]*n)

    first, second = frame(2), frame(3)
    first['ranges'][120] = .164
    first['ranges'][123] = .194
    first['ranges'][304:306] = [.159, .164]
    second['ranges'][305] = .159
    rows = [frame(1, 90), first, second]

    def split(complete, audit, profile):
        assert complete == [first, second]
        return [dict(stamp_ns=2, motion_authorized=False, self=[304], masked=[123, 304, 305]),
                dict(stamp_ns=3, motion_authorized=False, self=[305], masked=[305])]

    monkeypatch.setattr(motion_replay, '_split', split)
    out = motion_replay.scan_overlap(rows, audit='audit', profile='profile',
                                     sector=(-58, -52))
    assert (out['frames'], out['partial'], out['near_points'], out['self_points']) == (3, 1, 5, 2)
    assert (out['raw_near_frames'], out['remaining_near_frames']) == (2, 1)
    assert out['remaining_near_points'] == 3
    assert out['residual_pairs'] == {
        'rear_pair': {'distant_between': 1}, 'sector': {'adjacent': 1}}
    assert out['rear_pair'] == dict(points=2, self_points=0, shadow_points=1)
    assert out['front_right_164'] == dict(points=1, self_points=0, shadow_points=1)
    assert out['sector'] == dict(points=3, self_points=2, shadow_points=3, frames=2, lost_frames=1)
    assert first['ranges'][304:306] == [.159, .164] and not out['motion_authorized']
    with pytest.raises(ValueError):
        motion_replay.scan_overlap(rows[::-1], audit='audit', profile='profile')
    with pytest.raises(ValueError):
        motion_replay.scan_overlap(rows[:1], audit='audit', profile='profile')


def test_synthetic_overlap_preserves_raw_missing_and_distant_rays(monkeypatch):
    from . import motion_replay

    row = dict(stamp_ns=1, angle_min=0., angle_increment=tau/360,
               range_min=0., range_max=8., ranges=[2.]*360)
    row['ranges'][303:308] = [.164, None, 0., 2., .184]

    def split(rows, audit, profile):
        assert rows[0]['ranges'][303:308] == [.159, None, 0., 2., .184]
        return [dict(stamp_ns=1, motion_authorized=False, self=[303], masked=[303])]

    monkeypatch.setattr(motion_replay, '_split', split)
    out = motion_replay.scan_overlap([row], audit='audit', profile='profile',
                                     sector=(-58, -54), replay_mm=159)
    assert out['synthetic_mm'] == 159 and out['sector']['lost_frames'] == 1
    assert out['angular_gaps'] == dict(frames=0, includes_zero_frames=0,
                                       valid_endpoint_frames=0, max_deg=None, median_deg=None)
    assert row['ranges'][303] == .164 and not out['motion_authorized']
    with pytest.raises(ValueError):
        motion_replay.scan_overlap([row], audit='audit', profile='profile', replay_mm=159)


def test_residual_pair_gap_requires_valid_far_ray_and_real_seam(monkeypatch):
    from . import motion_replay

    def scan(stamp, values, length=360):
        return dict(stamp_ns=stamp, angle_min=0., angle_increment=tau/360,
                    range_min=.03, range_max=8., ranges=values+[2.]*(length-len(values)-1)+[.159])

    rows = [scan(1, [1., .164]), scan(2, [None, .164]), scan(3, [0., .164]),
            scan(4, [.164]), scan(5, [.164], length=358), scan(6, [8., .164])]

    def split(complete, audit, profile):
        return [dict(stamp_ns=r['stamp_ns'], motion_authorized=False, self=[], masked=[])
                for r in complete]

    monkeypatch.setattr(motion_replay, '_split', split)
    out = motion_replay.scan_overlap(rows, audit='audit', profile='profile', sector=(-4, 4))
    assert out['residual_pairs']['sector'] == {
        'distant_between': 1, 'no_distant_between': 3, 'adjacent': 1}
    assert out['remaining_near_points'] == 12 and not out['motion_authorized']


def _tie_replay(monkeypatch, beams, *, start=.7, hits=(), bins=229, step=1.57, **options):
    from math import radians

    from . import motion_replay

    row = dict(stamp_ns=1, angle_min=radians(start), angle_increment=radians(step),
               range_min=0., range_max=8., ranges=[2.]*bins)
    for index, depth in beams.items():
        row['ranges'][index] = depth
    original = row['ranges'].copy()

    def split(rows, audit, profile):
        return [dict(stamp_ns=1, motion_authorized=False, self=hits, masked=hits)]

    monkeypatch.setattr(motion_replay, '_split', split)
    out = motion_replay.scan_overlap([row], audit='audit', profile='profile', **options)
    assert row['ranges'] == original and not out['motion_authorized']
    return out


def test_tie_patterns_only_annotate_remaining_points(monkeypatch):
    # At 120.02°/123.16° and -56.29°/-54.72°. The first front ray fits a post.
    out = _tie_replay(monkeypatch, {76: .164, 78: .195, 193: .158, 194: .163}, hits=[193])
    assert out['cable_tie_candidates'] == {
        'rear_left': dict(frames=1, remaining_points=2, ambiguous_frames=0),
        'front_right': dict(frames=1, remaining_points=1, ambiguous_frames=0)}
    assert out['near_points'] == 4 and out['remaining_near_points'] == 3
    assert out['raw_near_frames'] == out['remaining_near_frames'] == 1
    assert out['residual_pairs']['rear_pair'] == {'distant_between': 1}
    adjacent = _tie_replay(monkeypatch, {76: .164, 77: .194}, start=1.55)
    assert adjacent['cable_tie_candidates']['rear_left']['remaining_points'] == 2


@pytest.mark.parametrize('index,depth', [(75, None), (77, 0.), (77, 8.), (79, .23)])
def test_rear_tie_needs_observed_background_on_both_sides_and_in_gap(monkeypatch, index, depth):
    out = _tie_replay(monkeypatch, {76: .164, 78: .193, index: depth})
    assert out['cable_tie_candidates']['rear_left'] == dict(
        frames=0, remaining_points=0, ambiguous_frames=1)
    assert out['remaining_near_frames'] == 1


@pytest.mark.parametrize('index,depth', [(192, None), (195, .2)])
def test_front_tie_rejects_missing_or_close_flanks(monkeypatch, index, depth):
    out = _tie_replay(monkeypatch, {193: .159, 194: .163, index: depth}, hits=[193])
    assert out['cable_tie_candidates']['front_right'] == dict(
        frames=0, remaining_points=0, ambiguous_frames=1)
    assert out['remaining_near_frames'] == 1


@pytest.mark.parametrize('beams,hits', [
    ({76: .164, 78: .213}, ()), ({76: .163, 78: .194}, ()), ({78: .194}, ()),
    ({194: .163}, ()), ({193: .158, 194: .163}, ()), ({193: .159, 194: .164}, (193,)),
    ({193: .160, 194: .163}, (193,)), ({192: .159, 193: .163}, (192,)),
])
def test_other_near_returns_are_not_tie_patterns(monkeypatch, beams, hits):
    out = _tie_replay(monkeypatch, beams, hits=hits)
    assert all(group['frames'] == 0 for group in out['cable_tie_candidates'].values())
    assert out['remaining_near_points'] == len(beams) - len(hits)


def test_synthetic_target_can_mimic_a_tie_and_still_veto_the_scan(monkeypatch):
    out = _tie_replay(monkeypatch, {193: .159, 194: .25}, hits=[193],
                      sector=(-55, -54), replay_mm=163)
    assert out['synthetic_mm'] == 163
    assert out['cable_tie_candidates']['front_right']['sector_points'] == 1
    assert out['sector']['lost_frames'] == 0
    assert out['remaining_near_points'] == out['remaining_near_frames'] == 1


def test_regridded_rear_wiring_is_a_candidate_only(monkeypatch):
    # The 164/193 mm pair lies at 121.58 and 123.19 degrees.
    out = _tie_replay(monkeypatch, {75: .164, 76: .193}, start=121.58-75*360/224,
                      bins=224, step=360/224)
    assert out['cable_tie_candidates']['rear_left']['remaining_points'] == 2
    assert out['remaining_near_points'] == 2 and out['remaining_near_frames'] == 1


@pytest.mark.parametrize('mm', [155, 156, 163])
def test_post_edge_without_background_remains_ambiguous(monkeypatch, mm):
    out = _tie_replay(monkeypatch, {189: .158, 190: mm/1000, 191: None},
                      start=306.6-190*360/224, bins=224, step=360/224, hits=[189])
    assert out['cable_tie_candidates']['front_right'] == dict(
        frames=0, remaining_points=0, ambiguous_frames=1)
    assert out['remaining_near_points'] == out['remaining_near_frames'] == 1


def test_future_last_ray_vetoes_fusion_even_when_odometry_covers_it():
    # Last ray lands one nanosecond after receipt. Keep near evidence but
    # never use the contradictory scan to establish observed clearance.
    stamp = 1_800_000_000_000_000_000
    row = dict(stamp_ns=stamp, angle_min=0., angle_increment=tau/225,
               range_min=.03, range_max=8., ranges=[2.]*224 + [.17],
               time_increment=1/4096, received_ns=stamp + 54_687_499)
    data = dict(odometry=[[stamp, 0., 0., 0.], [stamp + 60_000_000, 0., 0., 0.]],
                scans=[row])
    result = replay(data)
    assert result['counts'] == {'near_frames': 1, 'last_after_receipt': 1}
    assert not result['motion_authorized']
    row['received_ns'] += 1
    assert replay(data)['counts']['occupied'] == 1


def test_malformed_receipt_fails_before_motion_fusion():
    row = dict(stamp_ns=5, angle_min=0., angle_increment=tau/225,
               range_min=.03, range_max=8., ranges=[2.] * 225,
               time_increment=1/4096, received_ns=None)
    with pytest.raises(ValueError):
        replay(dict(odometry=[[5, 0., 0., 0.]], scans=[row]))


def test_residual_geometry_preserves_ambiguous_pairs_and_other_obstacles(monkeypatch):
    # Beam 74 at 121.116° and beam 76 at 124.359°.
    out = _tie_replay(monkeypatch, {1: .25, 74: .164, 75: 1.363, 76: .195, 77: None},
                      start=121.116-74*360/222, bins=222, step=360/222,
                      post_centers_mm=(90, -130, -90, 130))
    other, near, far = out['residual_details']
    assert other['pattern'] == 'other' and 'offset_mm' not in other
    assert near['pattern'] == 'rear_pair_first' and far['pattern'] == 'rear_pair_second'
    assert near['offset_mm'] == pytest.approx(11.655, abs=.002)
    assert far['offset_mm'] == pytest.approx(36.901, abs=.002)
    assert far['offset_bounds_mm'][0] == pytest.approx(36.886, abs=.001)
    assert far['previous_mm'] == 1363 and far['next_mm'] is None
    assert not far['background_observed'] and not near['background_observed']
    assert out['remaining_near_points'] == 3 and out['remaining_near_frames'] == 1


def test_residual_geometry_distinguishes_post_neighbor_from_free_space(monkeypatch):
    out = _tie_replay(monkeypatch, {188: .158, 189: .155, 190: None},
                      start=306.89-189*360/222, bins=222, step=360/222, hits=[188],
                      post_centers_mm=(90, -130, -90, 130))
    point, = out['residual_details']
    assert point['pattern'] == 'front_right_neighbor' and not point['background_observed']
    assert point['previous_mm'] == 158 and point['next_mm'] is None
    assert point['offset_mm'] == pytest.approx(6.757, abs=.002)
    assert point['offset_bounds_mm'][0] < point['offset_mm'] < point['offset_bounds_mm'][1]
    assert out['remaining_near_points'] == 1 and out['self_points'] == 1


@pytest.mark.parametrize('centers', [(90, 130, -90, 130), (90, -130, -90, float('nan'))])
def test_residual_geometry_rejects_inconsistent_survey(monkeypatch, centers):
    with pytest.raises(ValueError):
        _tie_replay(monkeypatch, {}, post_centers_mm=centers)


def test_journal_joins_returns_by_header_and_checks_geometry_and_depth():
    from .motion_replay import annotate_sources

    row = dict(stamp_ns=1000, angle_min=0., angle_increment=.03, ranges=[.164, 1.36, .195, None])
    frame = dict(row, raw_index=[2, 3, 1, None], relative_ns=[20, 30, 10, None],
                 packet_received_ns=[900, 900, 900, None])
    out = dict(residual_details=[dict(stamp_ns=1000, index=i) for i in (0, 2)],
               remaining_near_points=2, motion_authorized=False)
    annotate_sources(out, [row], [frame])
    assert [p['raw_index'] for p in out['residual_details']] == [2, 1]
    assert [p['relative_ns'] for p in out['residual_details']] == [20, 10]
    assert out['remaining_near_points'] == 2 and not out['motion_authorized']
    for bad in (dict(stamp_ns=999), dict(angle_increment=.031),
                dict(ranges=[.164, 1.36, .16, None]), dict(ranges=[.164, 1.36, .195, .12])):
        with pytest.raises(ValueError):
            annotate_sources(out, [row], [dict(frame, **bad)])


def test_raw_neighbors_do_not_treat_reordered_background_as_an_intervening_beam():
    from math import radians

    from .motion_replay import annotate_sources

    row = dict(stamp_ns=1, angle_min=radians(121.2), angle_increment=radians(1.6),
               ranges=[.164, 1.365, .192, None, 1.424, 1.535])
    frame = dict(row, raw_index=[2, 5, 1, None, 3, 0],
                 relative_ns=[None]*6, packet_received_ns=[42]*6)
    out = dict(residual_details=[dict(stamp_ns=1, index=i) for i in (0, 2)],
               post_centers_mm=(90, -130, -90, 130), motion_authorized=False,
               remaining_near_points=2)
    annotate_sources(out, [row], [frame])
    first, second = out['residual_details']
    assert first['raw_previous'] == dict(index=2, range_mm=192)
    assert first['raw_next'] == dict(index=4, range_mm=1424)
    assert second['raw_next'] == dict(index=0, range_mm=164)
    assert second['base_scan_mm'] == pytest.approx([-108.47, 158.42], abs=.02)
    assert second['center_distances_mm']['rear_left'] == pytest.approx(33.9, abs=.02)
    assert out['remaining_near_points'] == 2 and not out['motion_authorized']


def test_absent_source_neighbor_stays_unknown_without_crossing_rotation():
    from .motion_replay import annotate_sources

    row = dict(stamp_ns=1, angle_min=0., angle_increment=.03, ranges=[.16, None, .158])
    frame = dict(row, raw_index=[0, None, 2], relative_ns=[None]*3, packet_received_ns=[42]*3)
    out = dict(residual_details=[dict(stamp_ns=1, index=0)], motion_authorized=False)
    annotate_sources(out, [row], [frame])
    point, = out['residual_details']
    assert point['raw_previous'] is None and point['raw_next'] is None


def test_diagnostic_groups_raw_pairs_with_a_missing_flank_without_clearing():
    from .motion_replay import annotate_sources

    row = dict(stamp_ns=1, angle_min=-.96, angle_increment=.027,
               ranges=[.158, .155, 2., None, .2, None])
    frame = dict(row, raw_index=[3, 2, 1, None, 5, None],
                 relative_ns=[None]*6, packet_received_ns=[42]*6)
    out = dict(residual_details=[dict(stamp_ns=1, index=i) for i in (1, 4)],
               post_centers_mm=(90, -130, -90, 130), motion_authorized=False,
               remaining_near_points=2)
    annotate_sources(out, [row], [frame])
    front, lone = out['residual_details']
    assert front['raw_near_run'] == dict(first=2, last=3, flanks_known=False)
    assert lone['raw_near_run'] == dict(first=5, last=5, flanks_known=False)
    assert out['remaining_near_points'] == 2 and not out['motion_authorized']
    assert out['raw_pair_points'] == 1 and out['raw_pair_observations'] == 1


def test_grouping_counts_both_residuals_of_one_pair_once():
    from .motion_replay import annotate_sources

    row = dict(stamp_ns=3, angle_min=2.1, angle_increment=.028,
               ranges=[.164, 1.4, .193, 1.5])
    frame = dict(row, raw_index=[2, 3, 1, 0],
                 relative_ns=[None]*4, packet_received_ns=[42]*4)
    out = dict(residual_details=[dict(stamp_ns=3, index=i) for i in (0, 2)],
               motion_authorized=False)
    annotate_sources(out, [row], [frame])
    assert out['raw_pair_points'] == 2 and out['raw_pair_observations'] == 1
    for hit in out['residual_details']:
        assert hit['raw_near_run'] == dict(first=1, last=2, flanks_known=True)

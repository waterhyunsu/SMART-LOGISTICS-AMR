"""Unit tests use invented rays and times, never private classroom scans."""
import math
from types import SimpleNamespace

import pytest

from .field import FieldDetector, profile, summarize


def scan(values, start=0, step=2, low=0, high=100, name="laser"):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=name), angle_min=math.radians(start),
        angle_increment=math.radians(step), range_min=low, range_max=high,
        ranges=values,
    )


def test_bearing_not_index_and_no_unseen_bins_filled():
    a = profile(scan([2., .16, 1.], 56.3, 1.47))
    b = profile(scan([.16, 1.], 58.1, 1.49))
    assert a[58] == b[58] == .16
    assert 56 not in b
    assert profile(scan([1., 0, 0.16], 359.6, 1.48)) == {0: 1., 2: .16}


def test_invalid_zero_and_nearest_physical_return():
    assert profile(scan([0., -1., math.inf, math.nan, 101., .12])) == {
        0: None, 2: None, 4: None, 6: None, 8: None, 10: .12}
    assert profile(scan([.12, .16, .3], low=.16))[0] is None
    for pair in [[.18, math.nan], [1., .18], [.18, 1.], [math.nan, .18]]:
        assert profile(scan(pair, 1.4, 1.3))[2] == .18


@pytest.mark.parametrize("key,val", [
    ("angle_min", math.nan), ("range_min", -1.), ("range_max", 0),
    ("angle_increment", 0), ("angle_increment", -1.), ("range_max", math.inf),
    ("ranges", []), ("ranges", [1.]*182)])
def test_bad_scan(key, val):
    msg = scan([1., 2.])
    setattr(msg, key, val)
    with pytest.raises(ValueError):
        profile(msg)


def test_stats_distinguish_near_from_invalid_and_missing():
    rows = [{0: None, 2: .3, 4: 3.}] * 4 + [{2: 3., 4: .1, 8: None}]
    bins = summarize(rows)
    assert bins[0].candidate and bins[0].invalid == 4 and bins[0].seen == 4
    assert bins[2].candidate and bins[2].near == 4 and bins[2].invalid == 0
    assert not bins[4].candidate and bins[4].near == 1
    assert not bins[8].candidate and bins[8].seen == 1
    assert not bins[6].candidate and bins[6].seen == 0


def test_three_independent_windows_and_wrap():
    model = FieldDetector(size=5)
    msg = scan([math.nan, .2, 1., math.nan], 358)
    for i in range(1, 16):
        result = model.add(msg, i * 100_000_000)
        if i < 15:
            assert result is None
    assert result.fixed == (0, 4, 358)
    assert result.sectors == ((358, 0), (4, 4))
    for i in range(16, 21):
        result = model.add(scan([2., 2.]), i * 100_000_000)
    assert result.fixed == ()
    assert not result.motion_authorized


def test_coverage_of_one_angle_cannot_hide_loss_of_another():
    m = FieldDetector(size=5)
    for i in range(1, 16):
        msg = scan([math.nan, math.nan, 2.], start=0 if i <= 10 else 2)
        result = m.add(msg, i * 100_000_000)
    assert result.fixed == (2,)


@pytest.mark.parametrize("next_ns,frame", [
    (1_000_000_000, "laser"), (900_000_000, "laser"),
    (2_000_000_000, "laser"), (1_100_000_000, "other")])
def test_reset_on_time_gap_bad_clock_or_frame_change(next_ns, frame):
    m = FieldDetector(size=5)
    for i in range(1, 11):
        m.add(scan([.1, .1]), i*100_000_000)
    with pytest.raises(ValueError):
        m.add(scan([.1, .1], name=frame), next_ns)
    for i in range(1, 6):
        assert m.add(scan([.1, .1]), next_ns+i*100_000_000) is None


def test_all_invalid_is_not_a_localized_shadow():
    m = FieldDetector(size=5)
    for i in range(1, 16):
        result = m.add(scan([math.nan] * 180), i*100_000_000)
    assert result.fixed == () and not result.usable
    assert not result.motion_authorized


def test_variable_candidate_is_not_cleared_or_counted_as_fixed():
    m = FieldDetector(size=5)
    for i in range(1, 16):
        report = m.add(scan([math.nan if i <= 10 else 3., .19, 1.]), i*100_000_000)
    assert report.fixed == (2,) and report.intermittent == (0,)
    assert report.recent_near == (2,)
    for i in range(16, 21):
        report = m.add(scan([2., 2., 2.]), i*100_000_000)
    assert report.fixed == () and report.intermittent == (2,)
    assert report.recent_near == ()


def test_one_near_value_and_missing_coverage_are_not_clearance():
    m = FieldDetector(size=5)
    for i in range(1, 16):
        report = m.add(scan([.18 if i == 13 else 2., 1.]), i*100_000_000)
    assert not report.fixed and not report.intermittent
    assert report.recent_near == (0,)
    assert 4 in report.insufficient and 0 not in report.insufficient
    assert not report.motion_authorized


def test_incomplete_support_is_not_a_persistent_or_intermittent_positive():
    m = FieldDetector(size=5)
    for i in range(1, 16):
        report = m.add(scan([math.nan, 3.], start=0 if i <= 10 else 2), i*100_000_000)
    assert 0 in report.insufficient
    assert 0 not in report.intermittent


def test_bad_geometry_resets_prior_windows():
    m = FieldDetector(size=5)
    for i in range(1, 11):
        m.add(scan([1., .2]), i*100_000_000)
    with pytest.raises(ValueError):
        m.add(scan([1., .2], step=0), 1_100_000_000)
    for i in range(12, 17):
        assert m.add(scan([1., .2]), i*100_000_000) is None


def test_no_overlap_rejects_report_even_when_each_window_had_good_returns():
    detector = FieldDetector(size=5)
    for i in range(15):
        report = detector.add(scan([.2, 3.], start=4*(i//5)), (i+1)*100_000_000)
    assert not report.usable and len(report.insufficient) == 180
    assert report.recent_near == (8,)


def test_sensor_wide_dropout_never_becomes_a_collection_of_local_shadows():
    detector = FieldDetector(size=5)
    for i in range(15):
        report = detector.add(scan([.15, 2.] + [math.nan]*178), (i+1)*100_000_000)
    assert not report.usable and not report.fixed
    assert report.recent_near == (0,)


def test_exact_300mm_is_near_in_laserscan_float32():
    from array import array

    near, far = array('f', [.30, .301])
    bins = summarize([{0: near, 2: far}]*5)
    assert bins[0].near == 5 and bins[2].near == 0


@pytest.mark.parametrize('end', [math.nan, math.inf, math.radians(1), math.radians(7)])
def test_bad_angular_endpoints(end):
    m = scan([3., 2., 1.])
    m.angle_max = end
    with pytest.raises(ValueError):
        profile(m)


@pytest.mark.parametrize('degrees', [4, 5.7, 6])
def test_partial_final_interval_in_driver(degrees):
    m = scan([.15, 2., 3.])
    m.angle_max = math.radians(degrees)
    assert profile(m) == {0: .15, 2: 2., 4: 3.}


def test_offset_view_does_not_round_between_sectors_or_mark_a_clear_return():
    # A far and a missing return share the nominal bin at 64 degrees.
    msg = scan([2., math.nan, 1.], 63.15, 1.45)
    assert profile(msg)[64] == 2.
    assert profile(msg, phase=1)[65] is None
    even, odd = FieldDetector(size=5), FieldDetector(size=5, phase=1)
    for i in range(1, 16):
        first = even.add(msg, i*100_000_000)
        alternate = odd.add(msg, i*100_000_000)
    assert 64 not in first.fixed and alternate.fixed == (65,)
    assert not alternate.motion_authorized
    assert msg.ranges[0] == 2. and math.isnan(msg.ranges[1])


def test_offset_seam_joins_only_adjacent_sampled_cells():
    detector = FieldDetector(size=5, phase=1)
    for i in range(1, 16):
        r = detector.add(scan([.15, math.nan, 4.], start=359), i*100_000_000)
    assert r.sectors == ((359, 1),)
    assert r.recent_near == (359,)


def test_reject_mismatched_phase():
    with pytest.raises(ValueError):
        FieldDetector(phase=2)
    with pytest.raises(ValueError):
        summarize([{359: 1.}])

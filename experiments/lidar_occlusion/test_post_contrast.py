"""Synthetic LD08 journals. The two rays at 121° and 124° are adjacent in time."""
from math import radians

import pytest

from . import post_contrast


CENTERS = dict(front_right=(90, -130), rear_left=(-90, 130))


def sweep(stamp, depths=(.193, .164), flank=2.):
    ranges = [2.] * 240
    order = list(range(240))
    ranges[80:84] = [depths[1], 1.4, depths[0], flank]
    order[80:84] = [82, 80, 81, 83]
    if flank is None:
        order[83] = None
    return dict(stamp_ns=stamp, angle_min=radians(1.), angle_increment=radians(1.5),
                ranges=ranges, raw_index=order, tick_consistent=True)


def test_same_order_pair_recurs_across_background_change_without_clearing():
    first = [sweep(t) for t in range(1, 6)]
    second = [sweep(t, (.194, .164), flank=None) for t in range(6, 11)]
    result = post_contrast.compare(first, second, CENTERS)
    assert not result['motion_authorized']
    a, b = result['recordings']
    assert a['post_pairs']['rear_left']['repeated'] == 5
    assert b['post_pairs']['rear_left']['unknown_flank'] == 5
    assert b['post_pairs']['rear_left']['repeated'] == 5
    assert a['retained_near'] == b['retained_near'] == 10
    assert second[0]['ranges'][80:84] == [.164, 1.4, .194, None]


@pytest.mark.parametrize('change', ['reverse', 'farther', 'gap', 'extra', 'short'])
def test_pair_must_match_both_raw_rays_in_five_distinct_turns(change):
    first = [sweep(t) for t in range(1, 6)]
    second = [sweep(t) for t in range(6, 11)]
    last = second[-1]
    if change == 'reverse':
        last['raw_index'][80:83] = [81, 80, 82]
    if change == 'farther':
        last['ranges'][82] = .196
    if change == 'gap':
        last['raw_index'][80:83] = [82, 81, 80]
    if change == 'extra':
        last['ranges'][83] = .160
    if change == 'short':
        second.pop()
    a, b = post_contrast.compare(first, second, CENTERS)['recordings']
    assert a['post_pairs']['rear_left']['repeated'] == 0
    assert b['retained_near'] == 2*len(second) + int(change == 'extra')


def test_broad_surface_and_isolated_near_target_stay_outside_repeated_pairs():
    rows = [sweep(t) for t in range(1, 11)]
    for row in rows:
        row['ranges'][170:183] = [.29]*13
        row['ranges'][204] = .160
    report = post_contrast.compare(rows[:5], rows[5:], CENTERS)
    for stats in report['recordings']:
        assert stats['retained_near'] == 80
        assert stats['outside_pairs'] == 70
        assert stats['post_pairs']['rear_left']['repeated'] == 5


def test_reused_timestamps_do_not_establish_cross_scene_repetition():
    with pytest.raises(ValueError):
        post_contrast.compare([sweep(1)], [sweep(1)], CENTERS)

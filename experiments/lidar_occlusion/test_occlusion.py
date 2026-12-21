import math

import pytest

from . import occlusion as oc


def scan(yaw=0, holes=(), hits=(), step=1.0):
    values = [2.0] * (round(18 / step) + 1)
    for angle in holes:
        values[round((angle + 9) / step)] = math.nan
    for angle in hits:
        values[round((angle + 9) / step)] = 0.99
    return oc.Scan(yaw, -9, step, tuple(values))


def test_missing_wall_cannot_hide_leg_as_clear():
    view = scan(holes=[-1, 0, 1])
    assert oc.observe(view, oc.Sector(0, 1.5), (), 1.5).state == 'unknown'
    assert oc.observe(view, oc.Sector(4, 1), (), 1.5).state == 'observed'


def test_post_geometry_and_malformed_dimensions():
    assert oc.post(0, .1, .0055).half == pytest.approx(1.5758, abs=.001)
    for diameter in [0, -.01, .2, math.inf]:
        with pytest.raises(ValueError):
            oc.post(0, .1, diameter)


def test_persistence_in_sensor_frame_without_bare_scan():
    frames = [scan(yaw, holes=[-1, 0, 1]) for yaw in (0, 2, -4, 5)]
    frames.append(scan(holes=[4]))
    assert oc.detect_fixed(frames) == (oc.Sector(0, 1.5),)
    assert oc.detect_fixed(frames[1:] + [scan()]) == ()
    with pytest.raises(ValueError):
        oc.detect_fixed(frames[:1])


def test_angular_sampling_does_not_depend_on_indices():
    views = [scan(holes=[0]), scan(holes=[0], step=.5)]
    assert oc.detect_fixed(views) == (oc.Sector(0, .5),)


def test_wrap_around_zero_and_partial_view_do_not_join_unrelated_ends():
    rays = [math.nan, math.nan] + [2.] * 357 + [math.nan]
    full = oc.Scan(0, 0, 1, tuple(rays))
    assert oc.detect_fixed([full, full]) == (oc.Sector(0, 1.5),)
    partial = scan(holes=[-9, 9])
    assert len(oc.detect_fixed([partial, partial])) == 2
    assert oc.observe(partial, oc.Sector(179, 1), (), 1.5).state == 'unknown'


def test_reobserve_only_for_unresolved_sector_when_sim_turn_permitted():
    view = scan(holes=[-1, 0, 1])
    target = oc.Sector(0, 1.5)
    assert oc.choose_turn(view, target, (), 1.5) is None
    assert oc.choose_turn(scan(), target, (), 1.5, sim_turn_clear=True) is None
    assert oc.choose_turn(view, target, (), 1.5, sim_turn_clear=True) == 4
    second = oc.post(-4, .14, .0055)
    assert oc.choose_turn(view, target, (second,), 1.5, sim_turn_clear=True) == -4
    assert oc.choose_turn(view, target, (second,), 1.5, sim_turn_clear=True,
                          candidates=(2, 3, 4, 8, 9)) is None


def test_followup_uses_world_wedge_and_does_not_clear_a_partial_return():
    target = oc.Sector(0, 1.5)
    assert oc.observe(scan(-4, hits=[5]), target, (), 1.5).state == 'obstacle'
    assert oc.observe(scan(-4, holes=[3]), target, (), 1.5).state == 'unknown'
    assert oc.observe(scan(-4, hits=[0]), target, (), 1.5).state == 'observed'
    assert oc.observe(scan(4), target, (oc.Sector(-4, 1),), 1.5).state == 'unknown'
    assert oc.observe(scan(4, holes=[-3], hits=[-5]), target, (), 1.5).state == 'obstacle'


def test_near_return_is_never_erased_by_a_prior_or_missing_samples():
    view = oc.Scan(0, -1, 1, (math.inf, .2, -math.inf))
    target = oc.Sector(0, 1)
    assert oc.observe(view, target, (target,), 1.5).state == 'obstacle'
    assert oc.choose_turn(view, target, (), 1.5, sim_turn_clear=True) is None


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf, .01, 9.0, 0])
def test_invalid_range_is_unknown(bad):
    view = oc.Scan(0, -1, 1, (2, bad, 2))
    assert oc.observe(view, oc.Sector(0, .1), (), 1.5).state == 'unknown'


def test_bad_geometry_and_subsample_target_fail_closed():
    for step in [0, math.nan, -1, 190]:
        with pytest.raises(ValueError):
            oc.Scan(0, -1, step, (2, 2, 2))
    assert oc.observe(scan(), oc.Sector(.5, .01), (), 1.5).state == 'unknown'
    with pytest.raises(ValueError):
        oc.observe(scan(), oc.Sector(0, 1), (), math.nan)


def test_partial_blind_edge_and_close_edge_prevent_observed():
    target = oc.Sector(.4, .4)
    assert oc.observe(scan(holes=[1]), target, (), 1.5).state == 'unknown'
    assert oc.observe(scan(hits=[1]), target, (), 1.5).state == 'obstacle'
    assert oc.observe(scan(holes=[1]), oc.Sector(0, .5), (), 1.5).state == 'observed'


def test_candidate_between_beams_is_not_a_view():
    assert oc.choose_turn(scan(), oc.Sector(.5, .01), (), 1.5, sim_turn_clear=True) is None


def test_repeated_near_echo_is_a_candidate_and_still_blocks():
    view = oc.Scan(0, -1, 1, (2., .17, 2.))
    masks = oc.detect_fixed([view, view])
    assert masks == (oc.Sector(0, .5),)
    assert oc.observe(view, oc.Sector(0, 1), masks, 1.5).state == 'obstacle'


def test_off_axis_and_wrap_projection_require_real_bearings():
    s = oc.Scan(179, -9, 1, scan(holes=[0]).ranges)
    target = oc.Sector(179, .5)
    assert oc.choose_turn(s, target, (), 1.5, sim_turn_clear=True) == 2
    turned = oc.Scan(-179, -9, 1, scan(hits=[-2]).ranges)
    assert oc.observe(turned, target, (), 1.5).state == 'obstacle'

"""#69 input reduction on a private socket pair. No live goal or serial port."""
from dataclasses import replace
from math import nan, tau
from types import SimpleNamespace
import time

import pytest

from experiments.lidar_occlusion.motion_fusion import Pose
from .post_clearance import PostClearance
from .test_device_watchdog import Session
from .test_navigation import initial_observation


def laser(ns, **beams):
    stamp = SimpleNamespace(sec=4, nanosec=ns)
    scan = SimpleNamespace(header=SimpleNamespace(frame_id='base_scan', stamp=stamp),
                           angle_min=0., angle_max=359*tau/360, angle_increment=tau/360,
                           range_min=.03, range_max=8., scan_time=.1, time_increment=0.,
                           ranges=[2.]*360, intensities=[])
    for index, value in beams.items():
        scan.ranges[int(index)] = value
    return scan


@pytest.mark.parametrize('case', ['visible', 'unknown', 'box', 'near', 'other_stop', 'stale'])
def test_watchdog_never_grants_from_shadow(case):
    guard = PostClearance(offset_m=(-.064, 0.), radius_m=.22)
    body = laser(0)
    view = laser(0)
    if case == 'unknown':
        view.ranges[25] = nan
    elif case == 'box':
        body.ranges[0], view.ranges[0] = .74, nan
    elif case == 'near':
        body.ranges[180], view.ranges[180] = .25, nan
    guard.add(body, view, [Pose(4., 0., 0., 0.)], now_ns=4_010_000_000)
    obs = initial_observation(time.monotonic(), 'map_1', (0., 0., 0.))
    if case == 'other_stop':
        obs = replace(obs, clearance=False)
    result = guard.restrict(obs, scan_ns=4_000_000_000,
                            now_ns=4_180_000_000 if case == 'stale' else 4_030_000_000)
    assert result.stamp == obs.stamp
    session = Session()
    try:
        assert session.observe(goal=None, clearance=result.clearance,
                               raw_near_hits=result.raw_near_hits) == (case == 'visible')
    finally:
        session.port.close()
        session.p.close()
        session.c.close()


def test_pair_stamp_mismatch_invalidates_previous_evidence():
    guard = PostClearance(offset_m=(0., 0.), radius_m=.22)
    guard.add(laser(0), laser(0), [Pose(4., 0., 0., 0.)], now_ns=4_010_000_000)
    obs = initial_observation(time.monotonic(), 'map_1', (0., 0., 0.))
    with pytest.raises(ValueError):
        guard.add(laser(1), laser(2), [Pose(4., 0., 0., 0.)], now_ns=4_020_000_000)
    assert not guard.restrict(obs, scan_ns=4_000_000_000, now_ns=4_030_000_000).clearance


def test_untimed_pair_preserves_hits_and_invalidates_last_timed_view():
    guard = PostClearance(offset_m=(0., 0.), radius_m=.22)
    guard.add(laser(0), laser(0), [Pose(4., 0., 0., 0.)], now_ns=4_010_000_000)
    obs = initial_observation(time.monotonic(), 'map_1', (0., 0., 0.))
    assert guard.restrict(obs, scan_ns=4_000_000_000, now_ns=4_020_000_000).clearance
    guard.add(laser(30, **{'180': .25}), laser(30, **{'180': nan}), now_ns=4_030_000_000)
    for stamp in (4_000_000_030, 4_000_000_000):
        verdict = guard.restrict(obs, scan_ns=stamp, now_ns=4_040_000_000)
        assert not verdict.clearance and verdict.raw_near_hits == 1
    with pytest.raises(ValueError, match='only mask'):
        guard.add(laser(50), laser(50, **{'10': 3.}), now_ns=4_050_000_000)


def test_ordered_rays_still_need_a_complete_nanosecond_bracket():
    import struct
    from math import ceil

    guard = PostClearance(offset_m=(-.064, 0.), radius_m=.22)
    body = laser(0)
    epoch = 1_798_600_000_000_000_000
    body.header.stamp.sec = epoch//10**9
    body.time_increment, = struct.unpack('f', struct.pack('f', .000438))
    body.angle_increment, body.angle_max = tau/228, 227*tau/228
    body.ranges = [2.]*228
    span = ceil(body.time_increment*227*1e9)
    assert span == 99_425_998
    # The last two nanoseconds are indistinguishable on a float epoch clock.
    wall_poses = [Pose(t/1e9, 0., 0., 0.) for t in (epoch, epoch+span)]
    with pytest.raises(ValueError, match='future ray'):
        guard.add(body, body, wall_poses, now_ns=epoch+span-1)
    poses = [Pose(0., 0., 0., 0.), Pose((span-1)/1e9, 0., 0., 0.)]
    with pytest.raises(ValueError, match='bracket'):
        guard.add(body, body, poses, now_ns=epoch+span, epoch_ns=epoch)
    poses.append(Pose(span/1e9, 0., 0., 0.))
    guard.add(body, body, poses, now_ns=epoch+span, epoch_ns=epoch)
    obs = initial_observation(time.monotonic(), 'map_1', (0., 0., 0.))
    assert guard.restrict(obs, scan_ns=epoch, now_ns=epoch+span).clearance


def test_live_checks_skip_turns_and_stop_at_first_hidden_tile(monkeypatch):
    from experiments.lidar_occlusion.motion_fusion import _Frame

    guard = PostClearance(offset_m=(-.064, 0.), radius_m=.22)
    guard.add(laser(0), laser(0, **{'0': nan}), [Pose(4., 0., 0., 0.)], now_ns=4_010_000_000)
    obs = initial_observation(time.monotonic(), 'map_1', (0., 0., 0.))
    monkeypatch.setattr(guard.fusion, '_suggest', lambda *args: pytest.fail('computed a turn'))
    project = _Frame.sees
    calls = []

    def counted(*args, **kwargs):
        calls.append(1)
        return project(*args, **kwargs)

    monkeypatch.setattr(_Frame, 'sees', counted)
    for now in (4_020_000_000, 4_050_000_000):
        assert not guard.restrict(obs, scan_ns=4_000_000_000, now_ns=now).clearance
    assert len(calls) == 1


def test_clock_rollback_and_unconsumed_near_hit():
    guard = PostClearance(offset_m=(0., 0.), radius_m=.22)
    first = laser(0, **{'180': .25})
    guard.add(first, first, [Pose(4., 0., 0., 0.)], now_ns=4_150_000_000)
    next_scan = laser(100_000_000)
    with pytest.raises(ValueError):
        guard.add(next_scan, next_scan, [Pose(4.1, 0., 0., 0.)], now_ns=4_110_000_000)
    guard.add(next_scan, next_scan, [Pose(4.1, 0., 0., 0.)], now_ns=4_170_000_000)
    obs = initial_observation(time.monotonic(), 'map_1', (0., 0., 0.))
    result = guard.restrict(obs, scan_ns=4_100_000_000, now_ns=4_180_000_000)
    assert result.raw_near_hits == 1


@pytest.mark.parametrize('beams, clear', [({}, True), ({'0': .25}, False), ({'0': .30}, False),
                                          ({'0': nan}, False), ({'20': .55}, False),
                                          ({'20': .72}, True)])
def test_untimed_stationary_pair_checks_only_current_measured_corridor(beams, clear):
    guard = PostClearance(offset_m=(-.064, 0.), radius_m=.22)
    scan = laser(0, **beams)
    guard.add(scan, scan, poses=None, now_ns=4_010_000_000)
    obs = initial_observation(time.monotonic(), 'map_1', (0., 0., 0.))
    result = guard.restrict(obs, scan_ns=4_000_000_000, now_ns=4_020_000_000)
    assert result.clearance is clear
    assert result.raw_near_hits == int(0 < beams.get('0', 0) <= .30)
    if '20' in beams:
        assert scan.ranges[20] == beams['20']
    assert not guard.fusion.frames
    moving = guard.restrict(replace(obs, stopped=False), scan_ns=4_000_000_000,
                            now_ns=4_030_000_000)
    assert moving.clearance is (clear and beams != {'20': .72})
    assert not guard.restrict(obs, scan_ns=4_000_000_000, now_ns=4_180_000_000).clearance

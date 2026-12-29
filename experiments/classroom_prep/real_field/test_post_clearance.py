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

"""Synthetic stationary owner packets. No serial port, command or ROS graph."""
import math
from types import SimpleNamespace as Obj

import pytest

from .owner_visibility import StationaryViews


def send(audit, i, *, lag=1, moving=False, negative=False, stamp_override=None):
    stamp = i * 100_000_000 if stamp_override is None else stamp_override
    ts = Obj(sec=stamp//10**9, nanosec=stamp%10**9)
    for idx, topic in enumerate(('/odom', '/moveit/imu_corrected', '/joint_states',
                                 '/battery_state', '/scan'), 1):
        msg = Obj(header=Obj(stamp=ts, frame_id=''))
        if topic == '/scan':
            msg.header.frame_id = 'base_scan'
            msg.angle_min, msg.angle_increment = -math.pi, math.pi/180
            msg.range_min, msg.range_max = .16, 8.
            msg.ranges = [2.] * 360
            msg.ranges[180+128] = .18
            if negative:
                msg.ranges[180-49] = math.inf
        elif topic == '/battery_state':
            msg.present, msg.voltage = True, 12.
        elif topic == '/joint_states':
            msg.velocity = [0., 1. if moving else 0.]
        elif topic == '/odom':
            msg.header.frame_id = 'odom'
            msg.child_frame_id = 'base_footprint'
        audit.now = lambda: stamp+lag
        audit.sample(topic, msg, bytes([idx])*16, i)


def test_raw_hits_and_target_history_survive_two_disjoint_windows():
    audit = StationaryViews()
    for i in range(1, 41):
        send(audit, i, negative=i <= 20)
    data = audit.summary()
    assert not data['authorized'] and not data['motion_authorized']
    assert data['behind'] == 'unknown' and data['raw_near'] == 40
    assert data['window_frames'] == [20, 20] and data['source'] == 'INSPECTION_FEED'
    assert {-62, -57, -56, -55, -49, 128} <= set(data['targets_deg'])
    envelope = data['straight_sweep']
    assert envelope['timing_ready'] and envelope['raw_near'] == 40
    assert envelope['clearance'] == 'unknown' and not envelope['motion_authorized']
    assert 128 in envelope['reverse']['new_near_deg']
    assert -49 in envelope['forward']['new_near_deg']
    assert data['common_yaw_deg'] is not None
    assert data['no_direct_deg'] == [[-49, 128], [128]]
    assert data['local_timing_ready'] and not data['braking_verified']


@pytest.mark.parametrize('bad', ['future', 'stale', 'missing', 'duplicate', 'moving'])
def test_last_bad_sample_discards_entire_observation(bad):
    audit = StationaryViews()
    for i in range(1, 41):
        send(audit, i)
    with pytest.raises(ValueError):
        send(audit, 42 if bad == 'missing' else 41, moving=bad == 'moving',
             lag={'future': -1, 'stale': 180_000_000}.get(bad, 0),
             stamp_override=4_000_000_000 if bad == 'duplicate' else None)
        audit.summary()


def test_insufficient_sweeps():
    audit = StationaryViews()
    for i in range(1, 20):
        send(audit, i)
    with pytest.raises(ValueError):
        audit.summary()

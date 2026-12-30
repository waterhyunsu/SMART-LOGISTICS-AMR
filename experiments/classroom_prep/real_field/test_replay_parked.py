"""Jazzy LaserScan round trip in memory. No ROS node, graph or hardware."""
import json
import math

import pytest

from . import replay_parked as replay
from .stationary_amcl import Capture


LaserScan = pytest.importorskip('sensor_msgs.msg').LaserScan


@pytest.mark.parametrize('increment', [0., .00044])
def test_original_laser_geometry_and_timing_survive_replay(tmp_path, increment):
    from rclpy.serialization import deserialize_message, serialize_message

    msg = LaserScan(angle_min=-.25, angle_max=.125, angle_increment=.1, scan_time=.1,
                    time_increment=increment, range_min=.1, range_max=7.,
                    ranges=[1., math.inf, .24, 2.])
    msg.header.frame_id = 'base_scan'
    msg = deserialize_message(serialize_message(msg), LaserScan)
    capture = Capture(tmp_path/'record')
    capture.scan(msg, 42, received_ns=45)
    capture.finish([], {})
    row = json.loads((capture.directory/'capture.json').read_text())['scans'][0]
    assert row['received_ns'] == 45
    assert replay.scan_fallbacks([(0, 0, 'scan', row)]) == {}
    recovered, tf = replay.make_messages('scan', row)
    assert tf is None
    assert recovered.header.frame_id == msg.header.frame_id
    for name in ('angle_min', 'angle_max', 'angle_increment', 'scan_time',
                 'time_increment', 'range_min', 'range_max'):
        assert getattr(recovered, name) == getattr(msg, name)
    assert math.isnan(recovered.ranges[1]) and row['stamp_ns'] == 42


def test_legacy_fallbacks_are_only_for_playback(tmp_path):
    row = dict(stamp_ns=1, angle_min=0., angle_increment=.25, ranges=[1., 2., 3.],
               range_min=.1, range_max=7.)
    original = row.copy()
    timeline = [(0, 0, 'odom', []), (0, 0, 'scan', row),
                (1, 1, 'scan', dict(row, scan_time=0., frame_id='base_scan'))]
    assert replay.scan_fallbacks(timeline) == {
        'frame_id': 1, 'angle_max': 2, 'scan_time': 1, 'time_increment': 2}
    msg, _ = replay.make_messages('scan', row)
    assert row == original and msg.header.frame_id == 'base_scan'
    assert msg.angle_max == .5 and msg.scan_time == msg.time_increment == 0.
    replayed = Capture(tmp_path/'replayed')
    replayed.replay = True
    replayed.scan(msg, 2)
    replayed.finish([], {})
    record = json.loads((replayed.directory/'capture.json').read_text())
    assert record['source'] == 'OFFLINE_REPLAY'
    assert record['real_evidence'] is record['motion_authorized'] is False


def test_replay_does_not_relabel_an_unexpected_source(tmp_path):
    row = dict(frame_id='other_scan', angle_min=0., angle_increment=.25,
               range_min=.1, range_max=7., ranges=[.25, .3])
    msg, _ = replay.make_messages('scan', row)
    assert msg.header.frame_id == 'other_scan'
    with pytest.raises(ValueError, match='unexpected scan frame'):
        Capture(tmp_path/'held').scan(msg, 1)

"""No DDS graph required. All times below are synthetic measurements."""
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from .stationary_amcl import Localization, ScanWindow


pytest.importorskip('rclpy.time')
MS = 1_000_000
NOW = 10_000 * MS


def fixture_tf():
    loc = Localization.__new__(Localization)
    loc.odometry = deque((NOW - ms*MS, 0., 0., 0.) for ms in (6000, 170, 130, 90, 50, 10))
    loc.prior_end = MS
    loc.tf = NS(can_transform=Mock(return_value=True))
    return loc


def test_measured_common_sample_behind_latest_and_not_newer_than_scan():
    loc = fixture_tf()
    assert loc._initial_time(NOW, NOW).nanoseconds == NOW - 50*MS
    assert loc._initial_time(NOW - 100*MS, NOW).nanoseconds == NOW - 130*MS
    loc.tf.can_transform.side_effect = lambda a, b, t: t.nanoseconds <= NOW - 50*MS
    assert loc._initial_time(NOW, NOW).nanoseconds == NOW - 90*MS


@pytest.mark.parametrize('link', [('odom', 'base_footprint'), ('base_footprint', 'base_scan'),
                                  ('odom', 'base_scan')])
def test_missing_link_blocks_seed(link):
    loc = fixture_tf()
    loc.tf.can_transform.side_effect = lambda a, b, t: (a, b) != link
    assert loc._initial_time(NOW, NOW) is None


@pytest.mark.parametrize('delta', [-180*MS, 1])
def test_invalid_scan_or_odom_does_not_substitute_current_time(delta):
    loc = fixture_tf()
    assert loc._initial_time(NOW + delta, NOW) is None
    loc.odometry = [(NOW + delta,)]
    assert loc._initial_time(NOW, NOW) is None


def test_stale_only_or_duplicate_odom_has_no_covered_sample():
    loc = fixture_tf()
    loc.odometry = [(NOW - ms*MS,) for ms in (180, 10, 10)]
    assert loc._initial_time(NOW, NOW) is None


def test_delivery_delay_keeps_scan_without_publishing(monkeypatch):
    loc = fixture_tf()
    loc.map_seen, loc.seed_sent, loc.seed = True, False, (0., 0., 0.)
    loc.initial, loc.node, loc.source = Mock(), Mock(), Mock()
    loc.scans = []
    loc.window = ScanWindow()
    msg = NS(header=NS(frame_id='base_scan', stamp=NS(sec=10, nanosec=0)),
             angle_min=0., angle_increment=.01,
             range_min=.1, range_max=7., ranges=[.17, 2.])
    monkeypatch.setattr('time.time_ns', Mock(return_value=NOW))
    loc.scan(msg, NOW)
    monkeypatch.setattr('time.time_ns', Mock(side_effect=[NOW, NOW + 130*MS]))
    assert loc._deliver(msg) is False
    assert loc.scans[0]['stamp_ns'] == NOW and not loc.seed_sent
    loc.initial.publish.assert_not_called()

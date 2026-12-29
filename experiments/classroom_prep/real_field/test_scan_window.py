"""Raw sensor timing and bounded availability for localization stay independent."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from . import stationary_amcl as loc
from .peer_nav import Timing
from . import replay_parked as replay

MS = 1_000_000
NOW = 500*MS


@pytest.fixture
def clock(monkeypatch):
    timer = SimpleNamespace(time_ns=Mock(return_value=NOW),
                            monotonic_ns=Mock(return_value=NOW))
    monkeypatch.setattr(loc, 'time', timer)
    return timer


def test_future_waits_for_clock_and_tf_in_original_order(clock):
    raw = Timing()
    window = loc.ScanWindow()
    sent = []
    records = [object(), object()]
    for index, msg in enumerate(records):
        stamp = NOW+(index+1)*MS
        window.push(stamp, msg)
        raw.add(stamp, NOW)
    window.drain(lambda _: True, sent.append)
    assert not sent
    clock.time_ns.return_value += 3*MS
    window.drain(lambda stamp: stamp == NOW+2*MS, sent.append)
    assert not sent
    window.drain(lambda _: True, sent.append)
    assert sent == records
    assert raw.report()['future'] == 2 and not raw.report()['time_ready']
    assert window.summary()['max_ms'] == 2


@pytest.mark.parametrize('bad', ['age', 'elapsed', 'during_lookup', 'clock_step'])
def test_timing_evaluated_on_release(clock, bad):
    window, sent = loc.ScanWindow(), []
    window.push(NOW, 'unavailable')
    if bad == 'age':
        clock.time_ns.return_value += 180*MS
    if bad == 'elapsed':
        clock.monotonic_ns.return_value += 180*MS

    def lookup(stamp):
        if bad == 'during_lookup':
            clock.time_ns.return_value += 180*MS
        if bad == 'clock_step':
            clock.time_ns.return_value -= MS
        return True

    window.drain(lookup, sent.append)
    assert not sent and window.expired == 1


def test_reject_large_skew_and_overflow_and_duplicate(clock):
    window = loc.ScanWindow()
    for i in range(4):
        window.push(NOW+i, object())
    window.push(NOW+6*MS, object())
    assert len(window.frames) == 3 and window.rejected == 2
    with pytest.raises(ValueError):
        window.push(NOW, object())


def test_replay_records_cannot_be_reused_as_real(tmp_path):
    cap = loc.Capture(tmp_path/'out')
    cap.replay = True
    cap.finish([], {})
    data = json.loads((tmp_path/'out'/'capture.json').read_text())
    assert data['replay'] and data['source'] == 'OFFLINE_REPLAY'
    assert data['real_evidence'] is data['motion_authorized'] is False


def test_replay_has_no_robot_peer_and_requires_explicit_mode(monkeypatch):
    monkeypatch.setattr(replay.platform, 'machine', lambda: 'x86_64')
    monkeypatch.setattr(replay.Path, 'glob', lambda *a: ())
    env = dict(MOVEIT_OFFLINE_REPLAY='1', ROS_DISTRO='jazzy', ROS_DOMAIN_ID='79',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', SKIP_DEFAULT_XML='1')
    replay.check_env(env)
    for change in [dict(ROS_STATIC_PEERS='localhost'), dict(MOVEIT_OFFLINE_REPLAY='0'),
                   dict(ROS_DOMAIN_ID='0'), dict(ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET')]:
        with pytest.raises(ValueError):
            replay.check_env({**env, **change})


def test_replay_does_not_retime_relative_measurements():
    data = dict(motion_authorized=False,
                odometry=[[n*MS, 0., 0., 0.] for n in (1, 2, 3, 4)],
                scans=[dict(stamp_ns=n*MS) for n in (2, 4)])
    events = replay.events(data, 2)
    assert [(due, stamp) for due, stamp, k, _ in events if k == 'scan'] == [
        (-2*MS, 0), (0, 2*MS)]
    assert [(due, stamp) for due, stamp, k, _ in events if k == 'odom'] == [
        (0, 0), (MS, MS), (2*MS, 2*MS)]
    data['scans'][-1]['stamp_ns'] -= 1
    assert replay.events(data, 2)[-1][1:3] == (2*MS, 'odom')
    data['odometry'].reverse()
    with pytest.raises(ValueError):
        replay.events(data, 2)

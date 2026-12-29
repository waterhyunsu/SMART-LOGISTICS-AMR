"""Synthetic stationary records. No graph, hardware or private map required."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from . import stationary_amcl as loc
from .peer_nav import Timing


MS = 1_000_000
START = 2_000*MS
END = START + 19_200*MS


@pytest.fixture
def observation(tmp_path, monkeypatch):
    pytest.importorskip('rclpy.time')
    pytest.importorskip('scipy')
    from . import scan_seed

    run = loc.Localization.__new__(loc.Localization)
    loc.Capture.__init__(run, tmp_path/'record')
    run.window = loc.ScanWindow()
    run.poses = []
    run.path, run.hashes = tmp_path/'synthetic', ['map']
    run.seed, run.hypotheses = (0., 0., 0.), []
    run.map_seen = run.seed_sent = True
    run.tf = Mock()
    transform = run.tf.lookup_transform.return_value.transform
    transform.translation = SimpleNamespace(x=0., y=0., z=0.)
    transform.rotation = SimpleNamespace(x=0., y=0., z=0., w=1.)
    monkeypatch.setattr(loc, 'raster', lambda path: (run.hashes, (), []))
    monkeypatch.setattr(scan_seed, 'evaluate', lambda *a: {
        'inliers': 100, 'rays': 100, 'inlier_fraction': 1.})
    timing = {'/scan': Timing(), '/odom': Timing()}
    for stamp in range(START, END+1, 100*MS):
        for channel in timing.values():
            channel.add(stamp, stamp+MS)
        run.odometry.append((stamp, *run.seed))
        run.scans.append(dict(stamp_ns=stamp))
        if 5_000*MS <= stamp-START < 19_000*MS:
            run.window.sent += 1
            if (stamp-START) % (1_000*MS) == 0:
                run.poses.append(dict(stamp_ns=stamp, pose=run.seed))
    return run, timing


@pytest.mark.parametrize('case', ['ok', 'not_sent', 'pending', 'expired', 'rejected',
                                  'stale', 'source_gap', 'missing_odom',
                                  'short_scan', 'short_odom'])
def test_final_result_and_saved_diagnostics_agree(observation, case):
    run, timing = observation
    if case == 'not_sent':
        run.window.sent = 0
    elif case == 'pending':
        run.window.frames.append((END, END, object()))
    elif case in ('expired', 'rejected'):
        setattr(run.window, case, 1)
    elif case == 'stale':
        timing['/scan'].add(END+MS, END+181*MS)
    elif case == 'source_gap':
        timing['/odom'].add(END+180*MS, END+181*MS)
        assert timing['/odom'].report()['max_source_gap_ms'] == 180
    elif case == 'missing_odom':
        del timing['/odom']
    elif case == 'short_odom':
        run.odometry.pop()
    elif case == 'short_scan':
        run.scans.pop()
    expected = case == 'ok'
    assert run.finish([], timing) is expected
    record = json.loads((run.directory/'localization.json').read_text())
    assert record['diagnostics']['time_ready'] is expected
    drained = case not in ('short_odom', 'short_scan')
    assert record['diagnostics']['scan_window']['drained'] is drained
    assert record['motion_authorized'] is False


def test_last_scan_without_bracketing_odom_expires(observation, monkeypatch):
    run, timing = observation
    stamp = START+18_900*MS
    while run.odometry[-1][0] >= stamp:
        run.odometry.pop()
    clock = Mock(return_value=stamp)
    monkeypatch.setattr(loc, 'time', SimpleNamespace(time_ns=clock, monotonic_ns=clock))
    run.source = Mock()
    run.node = Mock()
    run._deliver = Mock()
    run.window.push(stamp, object())
    run._flush()
    assert len(run.window.frames) == 1
    clock.return_value += 180*MS
    run._flush()
    run._deliver.assert_not_called()
    assert all(v.report()['time_ready'] for v in timing.values())
    assert run.window.expired == 1 and not run.window.frames
    assert run.finish([], timing) is False


def test_drain_scans_are_preserved_without_queuing_new_work(observation):
    run, _ = observation
    run.scans.clear()
    run.prior_end = START-1
    run.window.push = Mock()
    msg = SimpleNamespace(header=SimpleNamespace(frame_id='base_scan'),
                          angle_min=0., angle_increment=.01, range_min=.1,
                          range_max=7., ranges=[.17, 2.])
    for dt in (4999, 5000, 18999, 19000, 19179, 19180):
        run.scan(msg, START+dt*MS)
        assert run._drained() is (dt >= 19180)
    assert len(run.scans) == 6
    assert [c.args[0]-START for c in run.window.push.call_args_list] == [5000*MS, 18999*MS]

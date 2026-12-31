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
    run.params({'ros__parameters': {}})
    run.tf = Mock()
    transform = run.tf.lookup_transform_full.return_value.transform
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
                run.poses.append(dict(stamp_ns=stamp, pose=run.seed, variance=[.001]*3))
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


@pytest.mark.parametrize('tolerance_s', [0., .5, 1.])
def test_amcl_comparison_uses_matching_map_correction_and_measured_odom(observation, tolerance_s):
    tf2 = pytest.importorskip('tf2_ros')
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time

    run, timing = observation
    run.params({'ros__parameters': {'transform_tolerance': tolerance_s}})
    run.tf = tf2.Buffer()
    stamp = run.poses[-1]['stamp_ns']

    def transform(parent, child, when, x):
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.header.stamp = Time(nanoseconds=when).to_msg()
        msg.transform.translation.x = x
        msg.transform.rotation.w = 1.
        run.tf.set_transform(msg, 'test')

    # The latest AMCL correction cancels odometry at the scan timestamp.
    # The previous map correction must not be compared with this estimate.
    if tolerance_s:
        transform('map', 'odom', stamp, -.09)
    transform('map', 'odom', stamp + round(tolerance_s*1e9), -.10)
    transform('odom', 'base_footprint', stamp, .10)
    assert run.finish([], timing)
    record = json.loads((run.directory/'localization.json').read_text())
    assert record['diagnostics']['map_to_odom_stamp_ns'] == stamp + round(tolerance_s*1e9)
    assert record['diagnostics']['tf_distance_m'] == pytest.approx(0.)
    assert record['tf_pose'] == pytest.approx([0., 0., 0.])


def test_position_and_clock_are_not_interchangeable(observation):
    run, timing = observation
    run.poses[-2]['variance'][1] = .004
    assert run.finish([], timing) is True
    record = json.loads((run.directory/'localization.json').read_text())
    assert record['diagnostics']['time_ready']
    assert record['diagnostics']['amcl_window']['problems'] == ['xy_variance']
    assert record['motion_authorized'] is False


@pytest.mark.parametrize('model', [None, 'beam', 'likelihood_field_prob'])
def test_replay_only_cell_centres(observation, model):
    run, _ = observation
    base = dict(ros__parameters=dict(laser_model_type='likelihood_field'))
    standard = run.params(base)['amcl']['ros__parameters']
    assert 'map_topic' not in standard
    run.centered, run.replay_model = True, model
    with pytest.raises(ValueError, match='offline replay'):
        run.params(base)
    run.replay = True
    modified = run.params(base)['amcl']['ros__parameters']
    assert modified['map_topic'] == run.CENTER_MAP != '/map'
    assert modified['laser_model_type'] == (model or 'likelihood_field')
    assert standard['laser_model_type'] == 'likelihood_field'
    assert base == dict(ros__parameters=dict(laser_model_type='likelihood_field'))


@pytest.mark.parametrize("parked", [True, False])
def test_only_validated_map_copy_is_shifted(observation, parked):
    run, _ = observation
    run.replay, run.parked_alignment, run.centered = not parked, parked, True
    run.source = Mock()
    run.centres = Mock()
    p = SimpleNamespace(x=1., y=-1., z=0.)
    q = SimpleNamespace(x=0., y=0., z=0., w=1.)
    origin = SimpleNamespace(position=p, orientation=q)
    info = SimpleNamespace(width=2, height=1, resolution=.05, origin=origin)
    grid = SimpleNamespace(header=SimpleNamespace(frame_id='map'), info=info, data=[-1, 0])
    run.geometry, run.cells = (2, 1, 1., -1., .05), [-1, 100]
    with pytest.raises(ValueError, match='map_server'):
        run.grid(grid)
    run.centres.publish.assert_not_called()
    grid.data[1] = 100
    run.grid(grid)
    sent, = run.centres.publish.call_args.args
    assert sent.data == grid.data == [-1, 100]
    assert sent.info.origin.position.x == pytest.approx(1.025)
    assert sent.info.origin.position.y == pytest.approx(-.975)
    assert p.x == 1. and p.y == -1. and grid.header.frame_id == 'map'


def test_probabilistic_replay_may_preserve_jazzy_beam_count_only(observation):
    run, _ = observation
    base = dict(ros__parameters=dict(laser_model_type='likelihood_field', max_beams=60))
    run.replay = True
    run.replay_model = 'likelihood_field_prob'
    normal = run.params(base)['amcl']['ros__parameters']
    run.replay_model = 'likelihood_field_prob_default_beams'
    variant = run.params(base)['amcl']['ros__parameters']
    assert normal['max_beams'] == 120
    assert variant == dict(normal, max_beams=60)
    assert base['ros__parameters']['max_beams'] == 60
    run.replay = False
    with pytest.raises(ValueError, match='offline replay'):
        run.params(base)


@pytest.mark.parametrize('replay,bad', [
    (False, -.001), (False, -1e-14), (True, -1.1e-12), (True, float('nan')),
    (True, float('inf')), (False, float('nan')), (False, float('inf'))])
def test_covariance_rejection_names_sample_and_reports_full_diagonal(observation, replay, bad):
    geometry = pytest.importorskip('geometry_msgs.msg')
    run, _ = observation
    run.replay = replay
    run.source = Mock()
    run.prior_end = START
    msg = geometry.PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.orientation.w = 1.
    msg.header.stamp.sec = 25
    msg.pose.covariance[7] = bad
    n = len(run.poses)
    with pytest.raises(ValueError, match='invalid AMCL covariance') as error:
        run.pose(msg)
    assert f'sample={n+1} diagonal={(0., bad, 0.)}' in str(error.value)
    assert len(run.poses) == n


def test_offline_covariance_retains_raw_values_and_all_five_estimates(observation):
    geometry = pytest.importorskip('geometry_msgs.msg')
    run, timing = observation
    run.replay, run.source, run.prior_end = True, Mock(), START
    run.poses.clear()
    msg = geometry.PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.orientation.w = 1.
    for sec in range(12, 17):
        msg.header.stamp.sec = sec
        msg.pose.covariance[0] = -5.27e-13 if sec == 12 else 2e-14
        msg.pose.covariance[7] = .003 if sec == 12 else 1e-6 if sec == 14 else .001
        msg.pose.covariance[35] = -1e-12 if sec == 13 else .001
        run.pose(msg)
    assert run.finish([], timing)
    record = json.loads((run.directory/'localization.json').read_text())
    assert record['source'] == 'OFFLINE_REPLAY'
    assert record['motion_authorized'] is record['real_evidence'] is False
    assert len(record['poses']) == 5
    first, second = record['poses'][:2]
    assert first['raw_variance'] == [-5.27e-13, .003, .001]
    assert first['variance'] == [1e-12, .003, .001]
    assert second['raw_variance'] == [2e-14, .001, -1e-12]
    assert second['variance'] == [2e-14, .001, 1e-12]
    assert record['diagnostics']['roundoff_candidates'] == [1, 2]
    assert record['diagnostics']['both_xy_std_at_most_1mm'] == [3]
    assert record['diagnostics']['amcl_window']['problems'] == ['xy_variance']


def test_jazzy_covariance_array_produces_serializable_diagnostics(observation):
    geometry = pytest.importorskip('geometry_msgs.msg')
    run, _ = observation
    run.source = Mock()
    run.prior_end = START
    msg = geometry.PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.orientation.w = 1.
    msg.pose.covariance[0] = .001
    for sec in range(25, 30):
        msg.header.stamp.sec = sec
        run.pose(msg)
    assert loc.convergence(run.seed, run.poses)['xy_variance_max_m2'] == .001


def test_parked_alignment_requires_consistent_independent_windows(observation):
    run, _ = observation
    run.seed_sent = False
    run.geometry = (149, 125, 0., 0., .05)
    run.hypotheses = [[dict(x=0., y=0., yaw=0.)], [dict(x=.04, y=.0, yaw=.0)]]
    with pytest.raises(ValueError, match='windows'):
        run.align_parked()
    assert not run.centered
    assert run.prior_std() == (.15, loc.math.radians(12))
    run.hypotheses[1][0]['x'] = .00625
    run.align_parked()
    assert run.prior_std() == pytest.approx((.075, loc.math.radians(6)))
    params = run.params({'ros__parameters': {}})['amcl']['ros__parameters']
    assert params['map_topic'] == run.CENTER_MAP != '/map'
    assert params['max_particles'] == 8000
    fast = run.params({'ros__parameters': {}}, f75_refresh=True)['amcl']['ros__parameters']
    assert (fast['min_particles'], fast['max_particles'], fast['max_beams']) == (1500, 2000, 38)
    assert fast['sigma_hit'] == .2 and params['sigma_hit'] == .075
    assert run.parked_budget['sigma_hit'] == .2
    assert fast['map_topic'] == run.CENTER_MAP
    assert params['laser_model_type'] == 'likelihood_field'
    assert run.seed == (0., 0., 0.)
    assert not run.replay
    run.replay_model = 'beam'
    with pytest.raises(ValueError):
        run.params({'ros__parameters': {}})


def test_f75_refresh_only_after_matching_pose_and_no_second_client(observation, monkeypatch):
    from contextlib import ExitStack
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan

    run, timing = observation
    run.poses.clear()
    run.source, run.prior_end = Mock(), START - 1
    run.parked_alignment = run.centered = True
    run.geometry = (100, 100, 0., 0., .05)
    node = Mock()
    node.resolve_topic_name.side_effect = lambda topic: topic
    now = START + 6_000*MS
    monkeypatch.setattr(loc, 'time', SimpleNamespace(time_ns=lambda: now,
                                                   monotonic_ns=lambda: now - START))
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.pose.pose.orientation.w = 1.
    with ExitStack() as stack:
        run.refresh_stack = stack
        run.attach(node, run.tf)
        run.next_update = 0
        pose.header.stamp = Time(nanoseconds=now).to_msg()
        with pytest.raises(ValueError, match='forwarded scan'):
            run.pose(pose)
        node.create_client.assert_not_called()
        for i in range(6):
            scan = LaserScan()
            scan.header.frame_id = "base_scan"
            stamp = START + (6000+i*100)*MS
            scan.header.stamp = Time(nanoseconds=stamp).to_msg()
            now = stamp + 10*MS
            run.window.push(stamp, scan)
            run.window.drain(lambda _: True, run._deliver)
            run.aligned.publish.assert_called_with(scan)
            if i == 0:
                node.create_client.assert_not_called()
            if i == 2:
                continue
            pose.header.stamp = scan.header.stamp
            run.pose(pose)
        node.create_client.assert_called_once()
        assert [c.args[0] for c in node.create_timer.call_args_list] == [.005, .05]
        node.create_client.return_value.call_async.assert_not_called()
        assert run.finish([], timing) is False
    node.destroy_timer.assert_called_once()
    node.destroy_client.assert_called_once()
    data = json.loads((run.directory/'localization.json').read_text())
    stats = data['diagnostics']['f75_refresh']
    assert (stats['forwarded'], stats['poses'], stats['missing']) == (6, 5, 1)
    assert stats['max_source_gap_ms'] == stats['max_receive_gap_ms'] == 200.
    assert stats['max_age_ms'] == 10. and stats['expired_before_next'] == 1
    assert not data['diagnostics']['time_ready']
    assert data['motion_authorized'] is False


def test_default_refresh_uses_only_the_original_client(observation, monkeypatch):
    from sensor_msgs.msg import LaserScan
    from rclpy.time import Time
    run, _ = observation
    node = Mock()
    run.attach(node, run.tf)
    run.next_update = START
    run.pending = None
    monkeypatch.setattr(loc, 'time', SimpleNamespace(time_ns=lambda: START))
    scan = LaserScan()
    scan.header.stamp = Time(nanoseconds=START).to_msg()
    run._deliver(scan)
    assert run.next_update == START + 900*MS
    node.create_client.return_value.call_async.assert_called_once()
    node.create_timer.assert_called_once_with(.005, run._flush)


def test_refresh_expiry_uses_sensor_age_plus_time_held(observation):
    run, _ = observation
    run.forwarded = {START, START + 100*MS}
    run.poses = [
        dict(stamp_ns=t, received_ns=t+80*MS, received_mono_ns=t-10*MS)
        for t in sorted(run.forwarded)]
    stats = run._refresh_report()
    assert stats['missing'] == stats['age_ge_180ms'] == 0
    assert stats['expired_before_next'] == 1

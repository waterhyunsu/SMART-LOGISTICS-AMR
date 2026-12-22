"""Exercise stationary checks and SIM isolation without attaching to a ROS graph."""
import json
import sys
from types import SimpleNamespace

import pytest

from mission_manager import preflight, web_gateway


@pytest.mark.parametrize('gateway,domain,peers', [
    (True, '0', ''), (True, '03', ''), (True, '233', ''),
    (True, '95', 'localhost;robot.example'), (False, '95', 'robot.example'),
])
def test_rejects_shared_domain_or_external_peers_before_ros_init(
        monkeypatch, tmp_path, gateway, domain, peers):
    monkeypatch.setenv('ROS_DOMAIN_ID', domain)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_STATIC_PEERS', peers)
    monkeypatch.setattr(preflight.rclpy, 'init', lambda **kw: pytest.fail('reached ROS'))
    output = tmp_path / 'check.json'
    with pytest.raises(SystemExit) as error:
        if gateway:
            web_gateway.main(['--cost-snapshot', 'not-needed.json'])
        else:
            monkeypatch.setattr(sys, 'argv', ['check', '--mode', 'MOCK', '--output', str(output)])
            preflight.main()
    assert error.value.code == 2
    assert not output.exists()


@pytest.mark.parametrize('count,transient', [
    (0, None), (1, None), (2, None), (0, '/clock'), (0, 'cmd_vel'),
    (0, 'scan'), (0, 'odom'), (0, 'bag_slots'), (0, 'stale_scan'), (0, 'stale_odom'),
    (0, 'slot_gap'), (0, 'slot_stale'), (0, 'slot_changed'), (0, 'slot_duplicate'),
    (0, 'slot_swapped'), (0, 'slot_unknown')])
def test_conflicting_publishers_during_stationary_capture(monkeypatch, tmp_path, count, transient):
    # Supply stationary measurements, including one reader, without publishing commands.
    cmd = SimpleNamespace(topic_type='geometry_msgs/msg/TwistStamped')
    active = None

    def publishers(name):
        if name == 'cmd_vel':
            return 2 if active == name else count
        return (0 if name == '/clock' else 1) + int(name == active)

    graph = SimpleNamespace(
        context=None, count_publishers=publishers,
        get_subscriptions_info_by_topic=lambda name: [cmd],
        get_publishers_info_by_topic=lambda name: (
            [cmd] * (2 if name == active else count) if name == 'cmd_vel'
            else [SimpleNamespace(endpoint_gid=[2 if active == 'slot_swapped'
                                               and name == 'bag_slots' else 1])]),
        destroy_node=lambda: None,
    )
    callbacks = {}
    graph.create_subscription = lambda typ, name, fn, qos: callbacks.update({name: fn})
    now = 10_000_000_000
    times = iter([0, 0, .1, 1] if transient else [0, 0, 1])

    class Sampling:
        def __init__(self, context):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def add_node(self, node):
            pass

        def spin_once(self, timeout_sec):
            nonlocal active
            active = transient if not active else None
            if active:
                return
            scan, odom = preflight.LaserScan(), preflight.Odometry()
            scan.header.frame_id = 'laser'
            scan.range_max, scan.angle_increment, scan.angle_max = 5., .1, .1
            scan.ranges = [1., 1.]
            for i in range(5):
                for msg in (scan, odom):
                    msg.header.stamp.sec = 9
                    msg.header.stamp.nanosec = 500_000_000 + i * 100_000_000
                if transient in ('stale_scan', 'stale_odom') and i < 4:
                    stale = scan if transient == 'stale_scan' else odom
                    stale.header.stamp.sec = 1
                callbacks['scan'](scan)
                callbacks['odom'](odom)
                slot = preflight.Int8MultiArray(data=[0, 0])
                stamp = now - (5 - i) * 100_000_000
                if transient == 'slot_gap' and i < 4:
                    stamp -= 2_000_000_000
                if transient == 'slot_stale' and i == 0:
                    stamp = now - 1_000_000_000
                if transient == 'slot_duplicate' and i == 3:
                    stamp -= 100_000_000
                if transient == 'slot_changed' and i == 3:
                    slot.data[1] = 1
                if transient == 'slot_unknown' and i == 3:
                    slot.data[0] = -1
                # Earlier samples were fresh when delivered, then the source stalled.
                monkeypatch.setattr('mission_manager.slot_topic.time_ns', lambda: stamp)
                callbacks['bag_slots'](slot, {'source_timestamp': stamp})

    out = tmp_path / 'stationary.json'
    monkeypatch.setenv('ROS_DOMAIN_ID', '96')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_STATIC_PEERS', 'localhost;127.0.0.1;::1')
    monkeypatch.setattr(sys, 'argv', ['check', '--mode', 'MOCK', '--seconds', '.5', '--output', str(out)])
    monkeypatch.setattr('mission_manager.slot_topic.time_ns', lambda: now)
    monkeypatch.setattr(preflight, 'SingleThreadedExecutor', Sampling)
    monkeypatch.setattr(preflight, 'time_ns', lambda: now)
    monkeypatch.setattr(preflight, 'monotonic', lambda: next(times))
    monkeypatch.setattr(preflight.rclpy, 'init', lambda **kw: None)
    monkeypatch.setattr(preflight.rclpy, 'try_shutdown', lambda: None)
    monkeypatch.setattr(preflight.rclpy, 'create_node', lambda name: graph)
    sys.argv.extend(['--expect', '00'])
    if transient == '/clock':
        with pytest.raises(SystemExit) as error:
            preflight.main()
        assert error.value.code == 2
        assert not out.exists()
        return
    if count > 1 or transient:
        with pytest.raises(SystemExit) as error:
            preflight.main()
        assert error.value.code == 1
    else:
        preflight.main()
    observation = json.loads(out.read_text())
    assert observation['stationary']
    assert observation['signals_present'] is (transient not in ('scan', 'odom', 'stale_scan', 'stale_odom'))
    bad_slots = transient == 'bag_slots' or (transient or '').startswith('slot_')
    assert observation['slots'] == ([None, None] if bad_slots else [False, False])
    conflicts = [transient] if transient and not transient.startswith(('stale_', 'slot_')) else []
    if transient == 'slot_swapped':
        conflicts.append('bag_slots')
    if count > 1:
        conflicts.append('cmd_vel')
    assert observation['publisher_conflicts'] == conflicts
    assert observation['motion_authorized'] is False
    assert observation['cmd_vel_publisher_count'] == count


def mock_observation():
    return dict(signals_present=True, stationary=True, slots=[None, None],
                scan_frames=5, odom_frames=5, laser_frames=['laser'],
                scans=[{0: 1.} for _ in range(5)], publisher_conflicts=[],
                cmd_vel_publisher_count=0, cmd_vel_subscribers=[], cmd_vel_publishers=[])


@pytest.fixture
def compare_baseline(monkeypatch, tmp_path):
    graph = SimpleNamespace(count_publishers=lambda name: 0, destroy_node=lambda: None)
    monkeypatch.setattr(preflight.rclpy, 'init', lambda **kw: None)
    monkeypatch.setattr(preflight.rclpy, 'try_shutdown', lambda: None)
    monkeypatch.setattr(preflight.rclpy, 'create_node', lambda name: graph)
    monkeypatch.setattr(preflight, 'capture', lambda node, seconds: mock_observation())
    monkeypatch.setenv('ROS_DOMAIN_ID', '92')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    baseline, after = tmp_path / 'before.json', tmp_path / 'after.json'
    monkeypatch.setattr(sys, 'argv', ['check', '--mode', 'MOCK', '--baseline', str(baseline),
                                      '--output', str(after)])

    def compare(extra_json=None, **changes):
        ref = mock_observation()
        ref.update(mode='MOCK', domain=92, motion_authorized=False)
        ref.update(changes)
        text = json.dumps(ref)
        if extra_json:
            text = '{' + extra_json + ', ' + text[1:]
        baseline.write_text(text)
        preflight.main()
        return json.loads(after.read_text())
    return compare


def test_valid_baseline_permits_only_a_stationary_comparison(compare_baseline):
    result = compare_baseline()
    assert result['review_angles_deg'] == []
    assert result['mode'] == 'MOCK' and result['motion_authorized'] is False


def test_baseline_accepts_one_far_angle_at_coverage_boundary(compare_baseline):
    result = compare_baseline(scans=[{0: 1.}] * 4 + [{0: .30}])
    assert result['review_angles_deg'] == result['insufficient_angles_deg'] == []


@pytest.mark.parametrize('samples,lost,insufficient', [(5, [2], []), (3, [], [2])])
def test_baseline_requires_coverage_before_reporting_new_shadow(
        compare_baseline, monkeypatch, tmp_path, samples, lost, insufficient):
    after = mock_observation()
    after['sampled_frames_by_angle'] = {0: 5, 2: samples}
    monkeypatch.setattr(preflight, 'capture', lambda node, seconds: after)
    with pytest.raises(SystemExit) as err:
        compare_baseline(scans=[{0: 1., 2: 1.}] * 5)
    assert err.value.code == 1
    result = json.loads((tmp_path / 'after.json').read_text())
    assert result['review_angles_deg'] == lost
    assert result['insufficient_angles_deg'] == insufficient
    assert not result['motion_authorized']


@pytest.mark.parametrize('changes', [
    {'extra_json': '"mode": "REAL"'}, {'extra_json': 'broken'},
    {'mode': 'REAL'}, {'laser_frames': ['other']}, {'signals_present': 'false'},
    {'stationary': 'false'}, {'motion_authorized': True},
    {'scans': []}, {'scans': [{}] * 5}, {'scans': [{0: 1.}] * 4},
    {'scans': [{0: float('nan')}] * 5}, {'scans': [{1: 2.}] * 5},
    {'scans': [{0: 0., 2: 1.}] * 5},
    {'scans': [{0: .20, 2: .30}] * 5},
    {'scans': [{0: 1.}] * 3 + [{0: .30}] * 2},
    {'scan_frames': 8}, {'odom_frames': 0},
    {'publisher_conflicts': ['cmd_vel']}, {'cmd_vel_publisher_count': 2},
    {'cmd_vel_type_mismatch': True}, {'review_angles_deg': [20]}, {'insufficient_angles_deg': [20]},
    {'cmd_vel_publisher_count': False}, {'cmd_vel_publisher_count': 1,
     'cmd_vel_publishers': ['Twist'], 'cmd_vel_subscribers': ['TwistStamped']},
    {'expected': [False, False], 'slots': [0, 0]},
    {'expected': [False, False], 'slots': [None, None]},
    {'expected': [False, False], 'slots': [False, False], 'publisher_conflicts': ['bag_slots']},
])
def test_bad_or_failed_baseline_cannot_certify_comparison(compare_baseline, tmp_path, changes):
    with pytest.raises(SystemExit) as error:
        compare_baseline(**changes)
    assert error.value.code == 2
    assert not (tmp_path / 'after.json').exists()

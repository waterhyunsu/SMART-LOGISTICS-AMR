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
    (0, 'scan'), (0, 'odom'), (0, 'bag_slots'), (0, 'stale_scan'), (0, 'stale_odom')])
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
        get_publishers_info_by_topic=lambda name: [cmd] * (2 if name == active else count),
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
            scan.range_max, scan.angle_increment, scan.ranges = 5., .1, [1.]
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
                callbacks['bag_slots'](slot, {'source_timestamp': now - (5 - i) * 100_000_000})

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
    assert observation['slots'] == ([None, None] if transient == 'bag_slots' else [False, False])
    conflicts = [transient] if transient and not transient.startswith('stale_') else []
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


@pytest.mark.parametrize('changes', [
    {'extra_json': '"mode": "REAL"'}, {'extra_json': 'broken'},
    {'mode': 'REAL'}, {'laser_frames': ['other']}, {'signals_present': 'false'},
    {'stationary': 'false'}, {'motion_authorized': True},
    {'scans': []}, {'scans': [{}] * 5}, {'scans': [{0: 1.}] * 4},
    {'scans': [{0: float('nan')}] * 5}, {'scans': [{1: 2.}] * 5},
    {'scan_frames': 8}, {'odom_frames': 0},
    {'publisher_conflicts': ['cmd_vel']}, {'cmd_vel_publisher_count': 2},
    {'cmd_vel_type_mismatch': True}, {'review_angles_deg': [20]},
    {'cmd_vel_publisher_count': False}, {'cmd_vel_publisher_count': 1,
     'cmd_vel_publishers': ['Twist'], 'cmd_vel_subscribers': ['TwistStamped']},
    {'expected': [False, False], 'slots': [0, 0]},
    {'expected': [False, False], 'slots': [None, None]},
])
def test_bad_or_failed_baseline_cannot_certify_comparison(compare_baseline, tmp_path, changes):
    with pytest.raises(SystemExit) as error:
        compare_baseline(**changes)
    assert error.value.code == 2
    assert not (tmp_path / 'after.json').exists()

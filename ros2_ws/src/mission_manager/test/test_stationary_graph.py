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
    (0, 'scan'), (0, 'odom'), (0, 'bag_slots')])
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
    assert observation['signals_present'] is (transient not in ('scan', 'odom'))
    assert observation['slots'] == ([None, None] if transient == 'bag_slots' else [False, False])
    conflicts = [transient] if transient else []
    if count > 1:
        conflicts.append('cmd_vel')
    assert observation['publisher_conflicts'] == conflicts
    assert observation['motion_authorized'] is False
    assert observation['cmd_vel_publisher_count'] == count

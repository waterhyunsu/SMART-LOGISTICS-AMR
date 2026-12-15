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


@pytest.mark.parametrize('count', [0, 1, 2])
def test_same_type_command_publishers_remain_distinguishable(monkeypatch, tmp_path, count):
    # Supply stationary measurements, including one reader, without publishing commands.
    cmd = SimpleNamespace(topic_type='geometry_msgs/msg/TwistStamped')
    graph = SimpleNamespace(
        context=None, count_publishers=lambda name: 0 if name == '/clock' else 1,
        get_subscriptions_info_by_topic=lambda name: [cmd],
        get_publishers_info_by_topic=lambda name: [cmd] * count,
        destroy_node=lambda: None,
    )
    callbacks = {}
    graph.create_subscription = lambda typ, name, fn, qos: callbacks.update({name: fn})
    now = 10_000_000_000
    times = iter([0, 0, 1])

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
            scan, odom = preflight.LaserScan(), preflight.Odometry()
            scan.header.frame_id = 'laser'
            scan.range_max, scan.angle_increment, scan.ranges = 5., .1, [1.]
            for i in range(5):
                for msg in (scan, odom):
                    msg.header.stamp.sec = 9
                    msg.header.stamp.nanosec = 500_000_000 + i * 100_000_000
                callbacks['scan'](scan)
                callbacks['odom'](odom)

    out = tmp_path / 'stationary.json'
    monkeypatch.setenv('ROS_DOMAIN_ID', '96')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_STATIC_PEERS', 'localhost;127.0.0.1;::1')
    monkeypatch.setattr(sys, 'argv', ['check', '--mode', 'MOCK', '--seconds', '.5', '--output', str(out)])
    monkeypatch.setattr(preflight, 'SingleThreadedExecutor', Sampling)
    monkeypatch.setattr(preflight, 'time_ns', lambda: now)
    monkeypatch.setattr(preflight, 'monotonic', lambda: next(times))
    monkeypatch.setattr(preflight.rclpy, 'init', lambda **kw: None)
    monkeypatch.setattr(preflight.rclpy, 'try_shutdown', lambda: None)
    monkeypatch.setattr(preflight.rclpy, 'create_node', lambda name: graph)
    if count > 1:
        with pytest.raises(SystemExit) as error:
            preflight.main()
        assert error.value.code == 1
    else:
        preflight.main()
    observation = json.loads(out.read_text())
    assert observation['signals_present'] and observation['stationary']
    assert observation['motion_authorized'] is False
    assert observation['cmd_vel_publisher_count'] == count

"""Graph-only launch tests. No child process, DDS domain or device is opened."""
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from . import field_runtime as runtime


@pytest.fixture
def graph(monkeypatch):
    pubs = {
        '/scan': ('lidar', 'sensor_msgs/msg/LaserScan'),
        '/moveit/imu_corrected': ('moveit_imu_corrector', 'sensor_msgs/msg/Imu'),
        '/imu': ('moveit_field_owner', 'sensor_msgs/msg/Imu'),
        '/joint_states': ('moveit_field_owner', 'sensor_msgs/msg/JointState'),
        '/battery_state': ('moveit_field_owner', 'sensor_msgs/msg/BatteryState'),
        '/odom': ('moveit_field_odom', 'nav_msgs/msg/Odometry'),
    }
    topics = {name: [SimpleNamespace(node_name=owner, topic_type=msg,
                                     node_namespace='/', endpoint_gid=bytes([i])*16)]
              for i, (name, (owner, msg)) in enumerate(pubs.items(), 1)}
    pins = {name: topics[name][0].endpoint_gid for name in ('/scan', '/moveit/imu_corrected')}
    node = Mock()
    node.count_publishers.return_value = 0
    node.get_publishers_info_by_topic.side_effect = lambda topic: topics[topic]
    process = Mock()
    process.poll.return_value = None
    process.wait.return_value = 0
    clock = SimpleNamespace(now=0.)
    def wait(duration):
        clock.now += duration
    monkeypatch.setattr(runtime, 'time', SimpleNamespace(monotonic=lambda: clock.now, sleep=wait))
    return node, pins, topics, process


def test_launch_pins_only_new_sources_after_spawn(tmp_path, monkeypatch, graph):
    node, pins, topics, process = graph
    expected = {name: pub[0].endpoint_gid for name, pub in topics.items() if name != '/imu'}
    delayed = {name: topics[name] for name in topics if name not in pins}
    topics.update({name: [] for name in delayed})
    binary = tmp_path/'field_owner'
    binary.touch(mode=0o700)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('MOVEIT_FIELD_PTY', raising=False)
    def spawn(*args, **kwargs):
        topics.update(delayed)
        topics['/odom'] = []
        return process
    monkeypatch.setattr('subprocess.Popen', spawn)
    monkeypatch.setattr(runtime.time, 'sleep', lambda dt: topics.update({'/odom': delayed['/odom']}))
    control = Mock(return_value=nullcontext('ready'))
    monkeypatch.setattr(runtime, 'control_session', control)
    with runtime.device_control_session(node, binary, None, 'map_1', sensor_gids=pins) as session:
        assert session == 'ready'
        assert control.call_args.kwargs['sensor_gids'] == expected
        assert len(pins) == 2
    process.wait.assert_called_once_with(timeout=3)


def test_deny_prior_owner_and_static_board_pins(graph):
    node, pins, topics, _ = graph
    with pytest.raises(ValueError, match='already present'):
        runtime._device_sources(node, pins)
    with pytest.raises(ValueError, match='pin the running'):
        runtime._device_sources(node, {**pins, '/odom': topics['/odom'][0].endpoint_gid})


@pytest.mark.parametrize('fault', ['conflict', 'missing', 'identity', 'namespace', 'type',
                                   'alias', 'lost', 'replaced', 'simulated', 'exited'])
def test_deny_untrusted_or_missing_sources(graph, fault):
    node, pins, topics, process = graph
    if fault == 'conflict':
        topics['/odom'] *= 2
    elif fault == 'missing':
        topics['/imu'] = []
    elif fault == 'identity':
        topics['/battery_state'][0].node_name = 'other'
    elif fault == 'namespace':
        topics['/joint_states'][0].node_namespace = '/other'
    elif fault == 'type':
        topics['/odom'][0].topic_type = 'other'
    elif fault == 'alias':
        topics['/imu'][0].endpoint_gid = topics['/battery_state'][0].endpoint_gid
    elif fault == 'lost':
        topics['/scan'] = []
    elif fault == 'replaced':
        topics['/moveit/imu_corrected'][0].endpoint_gid = b'x'*16
    elif fault == 'simulated':
        node.count_publishers.return_value = 1
    else:
        process.poll.return_value = 1
    with pytest.raises((ValueError, RuntimeError, TimeoutError)):
        runtime._device_sources(node, pins, process)


@pytest.mark.parametrize('name', ['moveit_parked_bias_probe', 'moveit_travel_bias_trial',
                                  '_NODE_NAME_UNKNOWN_', 'other'])
def test_stationary_or_unknown_corrector_cannot_supply_motor_session(graph, name):
    node, pins, topics, process = graph
    topics['/moveit/imu_corrected'][0].node_name = name
    with pytest.raises(ValueError, match='driving IMU'):
        runtime._device_sources(node, pins, process)


def test_changed_child_gid_during_discovery_is_a_fault(monkeypatch, graph):
    node, pins, topics, process = graph
    delayed = topics['/odom']
    topics['/odom'] = []
    def replace(dt):
        topics['/imu'][0].endpoint_gid = b'w'*16
        topics['/odom'] = delayed
    monkeypatch.setattr(runtime.time, 'sleep', replace)
    with pytest.raises(ValueError, match='unexpected sensor source'):
        runtime._device_sources(node, pins, process)
